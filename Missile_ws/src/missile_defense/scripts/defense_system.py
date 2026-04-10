#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
defense_system.py
=================
ROS1 node: Air-Defense System

Responsibilities
----------------
* Subscribes to /missile_states (JSON) – ballistic missile positions & velocities
* Radar: detect any ballistic missile that enters RADAR_RADIUS of the launcher
* Launches a DefenseMissile for each newly-detected target
* Two-phase guidance (mirrors the pygame logic):
    Phase 1 – "ascend"  : fly straight up for ASCEND_DURATION seconds
    Phase 2 – "chase"   : proportional-navigation homing toward the target
* Intercept check: when defense missile is within HIT_RADIUS of its target,
  declare intercept → delete both models → publish to /intercepted_missile
* Publishes intercept / miss statistics
"""

import rospy
import math
import json
import threading

from std_msgs.msg import String, Int32
from geometry_msgs.msg import Pose, Quaternion
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import (SpawnModel, DeleteModel, SetModelState)

# ── Launcher / Radar constants ────────────────────────────────────────────────
LAUNCHER_X     = -80.0    # m
LAUNCHER_Y     =   0.0
LAUNCHER_Z     =   0.0    # ground level

RADAR_RADIUS   = 100.0    # m  – detect within this sphere around launcher

# ── Defense-missile flight parameters ─────────────────────────────────────────
DEFENSE_SPEED       = 80.0   # m/s (increased from 60.0 for aggressive pursuit)
ASCEND_DURATION     = 0.8    # s   – vertical boost phase (reduced from 1.0 to faster intercept)
TURN_GAIN           = 5.0    # proportional navigation gain (increased from 4.5 for sharper turns)
GRAVITY             = 3.0    # must match missile_manager.py
HIT_RADIUS          = 12.0   # m   – proximity-fuze detonation radius (increased from 10.0)

UPDATE_HZ = 50
DT        = 1.0 / UPDATE_HZ

# ── SDF template for a defense missile ───────────────────────────────────────
DEFENSE_SDF_TEMPLATE = """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{model_name}">
    <static>false</static>
    <link name="body">

      <!-- Collision geometry: simple sphere for proximity detection -->
      <collision name="collision">
        <geometry>
          <sphere><radius>0.25</radius></sphere>
        </geometry>
      </collision>

      <!-- Main fuselage: cylinder along Z (vertical at launch) -->
      <visual name="fuselage">
        <pose>0 0 0  0 0 0</pose>
        <geometry>
          <cylinder><radius>0.22</radius><length>3.5</length></cylinder>
        </geometry>
        <material>
          <ambient>0.00 0.80 0.85 1</ambient>
          <diffuse>0.00 1.00 1.00 1</diffuse>
          <emissive>0.00 0.40 0.45 1</emissive>
          <specular>0.6 0.6 0.6 1</specular>
        </material>
      </visual>

      <!-- Nose -->
      <visual name="nose">
        <pose>0 0 1.9  0 0 0</pose>
        <geometry><sphere><radius>0.25</radius></sphere></geometry>
        <material>
          <ambient>0.00 0.60 0.65 1</ambient>
          <diffuse>0.00 0.75 0.80 1</diffuse>
          <emissive>0.00 0.30 0.30 1</emissive>
        </material>
      </visual>

      <!-- Guidance fins -->
      <visual name="fin_a">
        <pose>0 0.4 -0.8  0 0 0</pose>
        <geometry><box><size>0.05 0.8 1.0</size></box></geometry>
        <material><ambient>0.00 0.55 0.60 1</ambient></material>
      </visual>
      <visual name="fin_b">
        <pose>0 -0.4 -0.8  0 0 0</pose>
        <geometry><box><size>0.05 0.8 1.0</size></box></geometry>
        <material><ambient>0.00 0.55 0.60 1</ambient></material>
      </visual>
      <visual name="fin_c">
        <pose>0.4 0 -0.8  0 0 0</pose>
        <geometry><box><size>0.8 0.05 1.0</size></box></geometry>
        <material><ambient>0.00 0.55 0.60 1</ambient></material>
      </visual>
      <visual name="fin_d">
        <pose>-0.4 0 -0.8  0 0 0</pose>
        <geometry><box><size>0.8 0.05 1.0</size></box></geometry>
        <material><ambient>0.00 0.55 0.60 1</ambient></material>
      </visual>

      <!-- Rocket exhaust glow (bottom) -->
      <visual name="exhaust">
        <pose>0 0 -2.1  0 0 0</pose>
        <geometry><sphere><radius>0.35</radius></sphere></geometry>
        <material>
          <ambient>0.8 0.9 1.0 1</ambient>
          <diffuse>0.9 1.0 1.0 1</diffuse>
          <emissive>0.7 0.9 1.0 1</emissive>
        </material>
      </visual>

    </link>
  </model>
</sdf>"""

# ── Explosion marker SDF (brief flash) ────────────────────────────────────────
EXPLOSION_SDF_TEMPLATE = """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{model_name}">
    <static>true</static>
    <link name="body">
      <visual name="flash">
        <geometry><sphere><radius>4.0</radius></sphere></geometry>
        <material>
          <ambient>1.0 0.7 0.0 0.9</ambient>
          <diffuse>1.0 0.8 0.0 0.9</diffuse>
          <emissive>1.0 0.5 0.0 1.0</emissive>
        </material>
      </visual>
      <visual name="outer">
        <geometry><sphere><radius>6.5</radius></sphere></geometry>
        <material>
          <ambient>0.9 0.4 0.0 0.4</ambient>
          <diffuse>1.0 0.5 0.0 0.4</diffuse>
          <emissive>0.8 0.3 0.0 0.5</emissive>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


class DefenseMissileState:
    """
    Physics state for one defense missile.
    Mirrors the two-phase logic from the original pygame DefenceMissile class.
    """

    def __init__(self, name, target_name):
        self.name        = name
        self.target_name = target_name   # key into ballistic missile dict

        # Start at launcher position
        self.x   = float(LAUNCHER_X)
        self.y   = float(LAUNCHER_Y)
        self.z   = float(LAUNCHER_Z)

        # Phase 1: pure vertical ascent
        self.vx  = 0.0
        self.vy  = 0.0
        self.vz  = float(DEFENSE_SPEED)   # straight up

        self.phase        = 'ascend'
        self.ascend_timer = 0.0
        self.active       = True

    def update(self, target_state):
        """
        Advance one DT step.
        target_state: dict {'x','y','z','vx','vy','vz'} or None if target gone.
        Returns False when the missile should be removed.
        """
        if not self.active:
            return False

        if self.phase == 'ascend':
            # Boost phase: ascend while also moving toward target horizontally
            # (early intercept guidance)
            
            target_state_temp = target_state  # May be None during ascend
            
            # Calculate target direction if target exists
            if target_state_temp is not None:
                tx = target_state_temp['x']
                ty = target_state_temp['y']
                tz = target_state_temp['z']
                
                dx = tx - self.x
                dy = ty - self.y
                dz = tz - self.z
                dist = math.sqrt(dx*dx + dy*dy + dz*dz)
                
                if dist > 0.01:
                    # Desired velocity toward target
                    desired_vx = (dx / dist) * DEFENSE_SPEED * 0.7  # 70% speed during ascent
                    desired_vy = (dy / dist) * DEFENSE_SPEED * 0.7
                    desired_vz = DEFENSE_SPEED * 0.3 + (dz / dist) * DEFENSE_SPEED * 0.7
                    
                    # Blend in the horizontal guidance
                    blend = min(1.0, TURN_GAIN * DT * 0.5)  # Slower blend during ascent
                    self.vx += (desired_vx - self.vx) * blend
                    self.vy += (desired_vy - self.vy) * blend
            
            # Apply gravity and update position
            self.vz -= GRAVITY * DT
            self.x += self.vx * DT
            self.y += self.vy * DT
            self.z += self.vz * DT
            self.ascend_timer += DT

            if (self.ascend_timer >= ASCEND_DURATION or self.vz <= 0):
                self.phase = 'chase'
                rospy.loginfo(
                    f"[DefenseSystem] {self.name} entering CHASE phase "
                    f"at z={self.z:.1f}m, timer={self.ascend_timer:.2f}s, "
                    f"pos=({self.x:.1f},{self.y:.1f},{self.z:.1f})")

        elif self.phase == 'chase':
            if target_state is None:
                # Target already destroyed or left world – self-destruct
                self.active = False
                return False

            tx = target_state['x']
            ty = target_state['y']
            tz = target_state['z']

            dx   = tx - self.x
            dy   = ty - self.y
            dz   = tz - self.z
            dist = math.sqrt(dx*dx + dy*dy + dz*dz)
            
            # Detailed logging for debugging pursuit
            rospy.logdebug(
                f"[DefenseSystem] {self.name} chase | "
                f"DM=({self.x:.1f},{self.y:.1f},{self.z:.1f}) "
                f"TGT=({tx:.1f},{ty:.1f},{tz:.1f}) "
                f"dist={dist:.2f}m"
            )

            if dist > 0.01:
                # Desired velocity toward target (unit vector × speed)
                desired_vx = (dx / dist) * DEFENSE_SPEED
                desired_vy = (dy / dist) * DEFENSE_SPEED
                desired_vz = (dz / dist) * DEFENSE_SPEED

                # Smooth steering (proportional navigation blending)
                blend = min(1.0, TURN_GAIN * DT)
                self.vx += (desired_vx - self.vx) * blend
                self.vy += (desired_vy - self.vy) * blend
                self.vz += (desired_vz - self.vz) * blend

                # Maintain constant speed
                speed = math.sqrt(self.vx**2 + self.vy**2 + self.vz**2)
                if speed > 1e-6:
                    scale = DEFENSE_SPEED / speed
                    self.vx *= scale
                    self.vy *= scale
                    self.vz *= scale

            # In chase phase, no external gravity (thrust compensates)
            self.x += self.vx * DT
            self.y += self.vy * DT
            self.z += self.vz * DT

        # Out-of-world check
        if (self.z < -5.0 or self.z > 250.0 or
                abs(self.x) > 150.0 or abs(self.y) > 50.0):
            self.active = False
            return False

        return True

    def distance_to(self, target_state):
        dx = target_state['x'] - self.x
        dy = target_state['y'] - self.y
        dz = target_state['z'] - self.z
        return math.sqrt(dx*dx + dy*dy + dz*dz)

    def distance_to_launcher(self):
        dx = self.x - LAUNCHER_X
        dy = self.y - LAUNCHER_Y
        dz = self.z - LAUNCHER_Z
        return math.sqrt(dx*dx + dy*dy + dz*dz)


# ─────────────────────────────────────────────────────────────────────────────
class DefenseSystem:
    """
    ROS1 node: manages all defense missiles.
    """

    def __init__(self):
        rospy.init_node('defense_system', anonymous=False)
        rospy.loginfo("[DefenseSystem] Initialising…")

        self._lock = threading.Lock()

        # Live ballistic missile states  (name → dict)
        self._ballistic_states  = {}
        # Defense missiles currently in flight (name → DefenseMissileState)
        self._defense_missiles  = {}
        # Which ballistic missiles already have a defense missile assigned
        self._tracked_targets   = set()

        self._defense_idx     = 0
        self._explosion_idx   = 0
        self._intercept_count = 0
        self._spawned_models  = set()   # Gazebo model names we own

        # ── Gazebo services ───────────────────────────────────────────────────
        for svc in ['/gazebo/spawn_sdf_model',
                    '/gazebo/delete_model',
                    '/gazebo/set_model_state']:
            rospy.loginfo(f"[DefenseSystem] Waiting for {svc} …")
            rospy.wait_for_service(svc)

        self._spawn_srv  = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
        self._delete_srv = rospy.ServiceProxy('/gazebo/delete_model',    DeleteModel)
        self._state_srv  = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)

        # ── Publishers ────────────────────────────────────────────────────────
        self._intercept_pub = rospy.Publisher(
            '/intercepted_missile', String, queue_size=10)
        self._intercept_count_pub = rospy.Publisher(
            '/defense/intercept_count', Int32, queue_size=5, latch=True)

        # ── Subscribers ───────────────────────────────────────────────────────
        rospy.Subscriber('/missile_states', String, self._cb_missile_states)

        rospy.loginfo("[DefenseSystem] Ready. Radar active around "
                      f"({LAUNCHER_X}, {LAUNCHER_Y}, {LAUNCHER_Z}) "
                      f"r={RADAR_RADIUS} m")

    # ── State callback ────────────────────────────────────────────────────────

    def _cb_missile_states(self, msg):
        """Receive latest ballistic missile states from missile_manager."""
        try:
            states = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        with self._lock:
            self._ballistic_states = states

            # Find targets that have vanished (intercepted / missed by us or
            # ground hit) and remove their tracking entry
            gone = self._tracked_targets - set(states.keys())
            for name in gone:
                self._tracked_targets.discard(name)

    # ── Radar ─────────────────────────────────────────────────────────────────

    def _radar_detect(self):
        """
        Returns list of ballistic missile names newly in radar range
        that do not yet have a defense missile assigned.
        """
        detected = []
        for name, state in self._ballistic_states.items():
            if name in self._tracked_targets:
                continue
            dx   = state['x'] - LAUNCHER_X
            dy   = state['y'] - LAUNCHER_Y
            dz   = state['z'] - LAUNCHER_Z
            dist = math.sqrt(dx*dx + dy*dy + dz*dz)
            if dist <= RADAR_RADIUS:
                detected.append(name)
        return detected

    # ── Launch defense missile ────────────────────────────────────────────────

    def _launch_defense_missile(self, target_name):
        """Spawn a defense missile and assign it to target_name."""
        dm_name = f"defense_{self._defense_idx:04d}"
        self._defense_idx += 1

        dm = DefenseMissileState(dm_name, target_name)

        # Spawn in Gazebo at launcher position
        sdf = DEFENSE_SDF_TEMPLATE.format(model_name=dm_name)
        pose = Pose()
        pose.position.x = dm.x
        pose.position.y = dm.y
        pose.position.z = dm.z + 0.5   # slightly above ground for visuals
        pose.orientation.w = 1.0

        try:
            self._spawn_srv(dm_name, sdf, '', pose, 'world')
            self._spawned_models.add(dm_name)
            self._defense_missiles[dm_name] = dm
            self._tracked_targets.add(target_name)
            rospy.loginfo(
                f"[DefenseSystem] 🚀 Launched {dm_name} → targeting {target_name}")
        except Exception as exc:
            rospy.logerr(f"[DefenseSystem] Spawn failed: {exc}")

    # ── Explosion effect ──────────────────────────────────────────────────────

    def _spawn_explosion(self, x, y, z):
        """Spawn a brief explosion visual, then schedule its removal."""
        ex_name = f"explosion_{self._explosion_idx:04d}"
        self._explosion_idx += 1

        sdf  = EXPLOSION_SDF_TEMPLATE.format(model_name=ex_name)
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        pose.orientation.w = 1.0

        try:
            self._spawn_srv(ex_name, sdf, '', pose, 'world')
            self._spawned_models.add(ex_name)
            # Schedule deletion after 1.5 s in a background thread
            t = threading.Timer(1.5, self._delete_model, args=[ex_name])
            t.daemon = True
            t.start()
        except Exception:
            pass

    # ── Gazebo helpers ────────────────────────────────────────────────────────

    def _delete_model(self, name):
        if name in self._spawned_models:
            try:
                self._delete_srv(name)
                self._spawned_models.discard(name)
            except Exception as exc:
                rospy.logwarn(f"[DefenseSystem] Delete {name}: {exc}")

    def _set_model_pose(self, name, x, y, z):
        state = ModelState()
        state.model_name       = name
        state.pose.position.x  = x
        state.pose.position.y  = y
        state.pose.position.z  = z
        state.pose.orientation.w = 1.0
        state.reference_frame  = 'world'
        try:
            self._state_srv(state)
        except Exception as exc:
            rospy.logwarn(f"[DefenseSystem] SetModelState({name}): {exc}")

    # ── Main loop ─────────────────────────────────────────────────────────────

    def run(self):
        rate = rospy.Rate(UPDATE_HZ)
        rospy.loginfo(f"[DefenseSystem] Guidance loop running at {UPDATE_HZ} Hz.")

        stat_timer = 0

        while not rospy.is_shutdown():

            with self._lock:
                # 1. Radar sweep – launch for newly detected missiles
                newly_detected = self._radar_detect()
                for t_name in newly_detected:
                    self._launch_defense_missile(t_name)

                # 2. Snapshot current ballistic states & defense missiles
                b_states  = dict(self._ballistic_states)
                dm_items  = list(self._defense_missiles.items())

            # 3. Update each defense missile
            to_remove_dm = []

            for dm_name, dm in dm_items:
                target_state = b_states.get(dm.target_name)

                alive = dm.update(target_state)

                if not alive:
                    to_remove_dm.append(dm_name)
                    self._delete_model(dm_name)
                    with self._lock:
                        self._tracked_targets.discard(dm.target_name)
                    rospy.logwarn(f"[DefenseSystem] {dm_name} deactivated (target gone or out-of-bounds)")
                    continue

                # Update Gazebo model position BEFORE intercept check
                # This ensures we have the latest visual position
                self._set_model_pose(dm_name, dm.x, dm.y, dm.z)

                # Intercept check
                if target_state is not None:
                    dist = dm.distance_to(target_state)
                    
                    # Log every 10th frame to avoid spam
                    if int(stat_timer * 1000) % 200 == 0:
                        rospy.loginfo(
                            f"[DefenseSystem] {dm_name} → {dm.target_name}: "
                            f"dist={dist:.2f}m vs threshold={HIT_RADIUS}m | "
                            f"DM({dm.x:.1f},{dm.y:.1f},{dm.z:.1f}) "
                            f"TGT({target_state['x']:.1f},{target_state['y']:.1f},{target_state['z']:.1f})")
                    
                    if dist <= HIT_RADIUS:
                        # ── INTERCEPT! ──────────────────────────────────────
                        ix = (dm.x + target_state['x']) / 2.0
                        iy = (dm.y + target_state['y']) / 2.0
                        iz = (dm.z + target_state['z']) / 2.0

                        with self._lock:
                            self._intercept_count += 1
                            ic = self._intercept_count

                        rospy.loginfo(
                            f"[DefenseSystem] 💥 INTERCEPT #{ic}! "
                            f"{dm_name} destroyed {dm.target_name} "
                            f"at ({ix:.1f}, {iy:.1f}, {iz:.1f})")

                        # Notify missile_manager to delete the ballistic model
                        self._intercept_pub.publish(
                            String(data=dm.target_name))
                        self._intercept_count_pub.publish(
                            Int32(data=self._intercept_count))

                        # Explosion visual
                        self._spawn_explosion(ix, iy, iz)

                        # Remove defense missile
                        dm.active = False
                        to_remove_dm.append(dm_name)
                        self._delete_model(dm_name)

                        with self._lock:
                            self._tracked_targets.discard(dm.target_name)
                            self._ballistic_states.pop(dm.target_name, None)

                        continue

            # Clean up dead defense missiles
            with self._lock:
                for name in to_remove_dm:
                    self._defense_missiles.pop(name, None)

            # Periodic status log
            stat_timer += DT
            if stat_timer >= 5.0:
                stat_timer = 0
                with self._lock:
                    nb = len(self._ballistic_states)
                    nd = len(self._defense_missiles)
                rospy.loginfo(
                    f"[DefenseSystem] Status | "
                    f"Ballistic in air: {nb} | "
                    f"Defense in flight: {nd} | "
                    f"Intercepts: {self._intercept_count}")

            rate.sleep()


# ─────────────────────────────────────────────────────────────────────────────
if __name__ == '__main__':
    try:
        node = DefenseSystem()
        node.run()
    except rospy.ROSInterruptException:
        pass
