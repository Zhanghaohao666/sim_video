#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
missile_manager.py
==================
ROS1 node: Ballistic Missile Manager

Responsibilities
----------------
* Listens to /launch_ballistic (std_msgs/String, JSON) for spawn commands
* Simulates projectile motion (horizontal flight + gravity)
* Spawns / updates / deletes Gazebo models via gazebo_msgs services
* Publishes missile states to /missile_states (JSON) for the defense system
* Listens to /intercepted_missile (std_msgs/String) to remove killed missiles
* Publishes miss count / hit-ground events

Coordinate System (Gazebo world)
---------------------------------
  X : -100 (launcher side)  to +100 (enemy side)
  Y : depth (always 0 – planar 2.5-D simulation)
  Z : altitude (0 = ground)
"""

import rospy
import math
import json
import threading
import random

from std_msgs.msg import String, Int32
from geometry_msgs.msg import Pose, Point, Quaternion
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import (SpawnModel, SpawnModelRequest,
                              DeleteModel, DeleteModelRequest,
                              SetModelState, SetModelStateRequest)

# ── Simulation constants ───────────────────────────────────────────────────────
SPAWN_X       =  90.0   # m – enemy side
SPAWN_Y       =   0.0
GRAVITY       =   3.0   # m/s² (reduced for gameplay balance)
BALLISTIC_VX  = -20.0   # m/s – always flies in –X direction
UPDATE_HZ     =  50
DT            = 1.0 / UPDATE_HZ

WORLD_X_MIN   = -110.0
WORLD_X_MAX   =  110.0
WORLD_Z_MIN   =    0.0   # ground
WORLD_Z_MAX   =  200.0

# ── SDF template for a ballistic missile ──────────────────────────────────────
# Cylinder rotated 90° around Y so it lies along X axis (horizontal)
# Nose sphere at front (+X), exhaust glow at rear (–X)
BALLISTIC_SDF_TEMPLATE = """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{model_name}">
    <static>true</static>
    <link name="body">

      <!-- Main fuselage: cylinder along X axis -->
      <visual name="fuselage">
        <pose>0 0 0  0 1.5708 0</pose>
        <geometry>
          <cylinder><radius>0.30</radius><length>5.0</length></cylinder>
        </geometry>
        <material>
          <ambient>0.85 0.08 0.08 1</ambient>
          <diffuse>1.00 0.10 0.10 1</diffuse>
          <emissive>0.30 0.00 0.00 1</emissive>
          <specular>0.5 0.5 0.5 1</specular>
        </material>
      </visual>

      <!-- Nose (front sphere) -->
      <visual name="nose">
        <pose>2.6 0 0  0 0 0</pose>
        <geometry><sphere><radius>0.32</radius></sphere></geometry>
        <material>
          <ambient>0.70 0.05 0.05 1</ambient>
          <diffuse>0.80 0.06 0.06 1</diffuse>
          <emissive>0.20 0.00 0.00 1</emissive>
        </material>
      </visual>

      <!-- Fins (flat boxes) -->
      <visual name="fin_top">
        <pose>-1.8 0 0.6  0 0 0</pose>
        <geometry><box><size>1.2 0.05 1.2</size></box></geometry>
        <material><ambient>0.60 0.05 0.05 1</ambient></material>
      </visual>
      <visual name="fin_bottom">
        <pose>-1.8 0 -0.6  0 0 0</pose>
        <geometry><box><size>1.2 0.05 1.2</size></box></geometry>
        <material><ambient>0.60 0.05 0.05 1</ambient></material>
      </visual>
      <visual name="fin_left">
        <pose>-1.8 -0.6 0  0 0 0</pose>
        <geometry><box><size>1.2 1.2 0.05</size></box></geometry>
        <material><ambient>0.60 0.05 0.05 1</ambient></material>
      </visual>
      <visual name="fin_right">
        <pose>-1.8 0.6 0  0 0 0</pose>
        <geometry><box><size>1.2 1.2 0.05</size></box></geometry>
        <material><ambient>0.60 0.05 0.05 1</ambient></material>
      </visual>

      <!-- Exhaust plume (rear glow) -->
      <visual name="exhaust">
        <pose>-3.0 0 0  0 0 0</pose>
        <geometry><sphere><radius>0.45</radius></sphere></geometry>
        <material>
          <ambient>1.0 0.55 0.0 1</ambient>
          <diffuse>1.0 0.70 0.0 1</diffuse>
          <emissive>1.0 0.45 0.0 1</emissive>
        </material>
      </visual>

    </link>
  </model>
</sdf>"""


class BallisticMissileState:
    """Pure-Python physics state for one ballistic missile."""

    def __init__(self, name, spawn_z):
        self.name   = name
        self.x      = float(SPAWN_X)
        self.y      = float(SPAWN_Y)
        self.z      = float(spawn_z)
        self.vx     = float(BALLISTIC_VX)
        self.vy     = 0.0
        self.vz     = 0.0          # zero initial vertical velocity → parabolic arc
        self.active = True

    def update(self):
        """Advance physics by one time step. Returns False if missile is dead."""
        if not self.active:
            return False

        # Projectile motion: horizontal constant velocity + gravity on Z
        self.vz -= GRAVITY * DT
        self.x  += self.vx * DT
        self.y  += self.vy * DT
        self.z  += self.vz * DT

        # Check boundaries
        if (self.z <= WORLD_Z_MIN or
                self.x < WORLD_X_MIN or
                self.x > WORLD_X_MAX):
            self.active = False
            return False
        return True

    def as_dict(self):
        return {
            'x': round(self.x, 3),
            'y': round(self.y, 3),
            'z': round(self.z, 3),
            'vx': round(self.vx, 3),
            'vy': round(self.vy, 3),
            'vz': round(self.vz, 3),
        }


# ─────────────────────────────────────────────────────────────────────────────
class MissileManager:
    """
    ROS1 node managing all ballistic missiles:
    spawn → simulate → update Gazebo → cleanup.
    """

    def __init__(self):
        rospy.init_node('missile_manager', anonymous=False)
        rospy.loginfo("[MissileManager] Initialising…")

        self._lock         = threading.Lock()
        self._missiles     = {}          # name → BallisticMissileState
        self._missile_idx  = 0
        self._miss_count   = 0
        self._spawned_set  = set()       # names already in Gazebo

        # ── Wait for Gazebo services ──────────────────────────────────────────
        for svc in ['/gazebo/spawn_sdf_model',
                    '/gazebo/delete_model',
                    '/gazebo/set_model_state']:
            rospy.loginfo(f"[MissileManager] Waiting for {svc}...")
            rospy.wait_for_service(svc)

        self._spawn_srv  = rospy.ServiceProxy('/gazebo/spawn_sdf_model',  SpawnModel)
        self._delete_srv = rospy.ServiceProxy('/gazebo/delete_model',     DeleteModel)
        self._state_srv  = rospy.ServiceProxy('/gazebo/set_model_state',  SetModelState)

        # ── Publishers ────────────────────────────────────────────────────────
        self._states_pub = rospy.Publisher(
            '/missile_states', String, queue_size=5, latch=True)
        self._miss_pub   = rospy.Publisher(
            '/defense/miss_count', Int32, queue_size=5, latch=True)

        # ── Subscribers ───────────────────────────────────────────────────────
        rospy.Subscriber('/launch_ballistic',  String, self._cb_launch)
        rospy.Subscriber('/intercepted_missile', String, self._cb_intercepted)

        rospy.loginfo("[MissileManager] Ready.")
        rospy.loginfo("[MissileManager] Launch a missile:")
        rospy.loginfo('  rostopic pub /launch_ballistic std_msgs/String '
                      '\'{"height": 50.0}\' --once')

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _cb_launch(self, msg):
        """Receive launch command and spawn a new ballistic missile."""
        try:
            data   = json.loads(msg.data)
            height = float(data.get('height', random.uniform(35.0, 75.0)))
            height = max(10.0, min(height, 90.0))
        except (ValueError, KeyError, json.JSONDecodeError):
            height = random.uniform(35.0, 75.0)

        name = f"ballistic_{self._missile_idx:04d}"
        self._missile_idx += 1

        missile = BallisticMissileState(name, height)

        # Spawn in Gazebo (blocking service call – done in callback thread)
        sdf = BALLISTIC_SDF_TEMPLATE.format(model_name=name)
        pose = Pose()
        pose.position.x = missile.x
        pose.position.y = missile.y
        pose.position.z = missile.z
        pose.orientation.w = 1.0

        try:
            self._spawn_srv(name, sdf, '', pose, 'world')
            self._spawned_set.add(name)
            with self._lock:
                self._missiles[name] = missile
            rospy.loginfo(
                f"[MissileManager] ✈  Launched {name} | "
                f"pos=({missile.x:.0f}, {missile.y:.0f}, {missile.z:.0f})")
        except Exception as exc:
            rospy.logerr(f"[MissileManager] Spawn failed: {exc}")

    def _cb_intercepted(self, msg):
        """Defense system notified us that a missile was intercepted."""
        name = msg.data.strip()
        with self._lock:
            m = self._missiles.get(name)
            if m:
                m.active = False
        self._delete_model(name)
        rospy.loginfo(f"[MissileManager] 💥 {name} intercepted & removed.")

    # ── Gazebo helpers ────────────────────────────────────────────────────────

    def _delete_model(self, name):
        if name in self._spawned_set:
            try:
                self._delete_srv(name)
                self._spawned_set.discard(name)
            except Exception as exc:
                rospy.logwarn(f"[MissileManager] Delete {name} failed: {exc}")

    def _set_model_pose(self, name, x, y, z):
        state = ModelState()
        state.model_name = name
        state.pose.position.x = x
        state.pose.position.y = y
        state.pose.position.z = z
        state.pose.orientation.w = 1.0
        state.reference_frame   = 'world'
        try:
            self._state_srv(state)
        except Exception:
            pass   # Gazebo might drop frames under load – that is fine

    # ── Main loop ─────────────────────────────────────────────────────────────

    def run(self):
        rate = rospy.Rate(UPDATE_HZ)
        rospy.loginfo("[MissileManager] Physics loop running at "
                      f"{UPDATE_HZ} Hz.")

        while not rospy.is_shutdown():
            to_remove = []
            states_snapshot = {}

            with self._lock:
                items = list(self._missiles.items())

            for name, missile in items:
                if not missile.active:
                    to_remove.append(name)
                    continue

                alive = missile.update()

                if not alive:
                    # Missile hit ground or left world
                    rospy.logwarn(
                        f"[MissileManager] ⚠  {name} MISSED! "
                        f"pos=({missile.x:.1f}, {missile.z:.1f})")
                    self._miss_count += 1
                    self._miss_pub.publish(Int32(data=self._miss_count))
                    to_remove.append(name)
                    self._delete_model(name)
                    continue

                # Update Gazebo model position
                self._set_model_pose(name, missile.x, missile.y, missile.z)
                states_snapshot[name] = missile.as_dict()

            # Clean up dead missiles
            with self._lock:
                for name in to_remove:
                    self._missiles.pop(name, None)

            # Publish current states for defense system
            self._states_pub.publish(String(data=json.dumps(states_snapshot)))

            rate.sleep()


# ─────────────────────────────────────────────────────────────────────────────
if __name__ == '__main__':
    try:
        node = MissileManager()
        node.run()
    except rospy.ROSInterruptException:
        pass
