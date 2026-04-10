#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
debug_monitor.py
================
Real-time monitoring tool for debugging missile intercept issues.

Usage:
  rosrun missile_defense debug_monitor.py
"""

import rospy
import json
import math
from std_msgs.msg import String, Int32

# Launcher position (must match defense_system.py)
LAUNCHER_X = -80.0
LAUNCHER_Y = 0.0
LAUNCHER_Z = 0.0

class DebugMonitor:
    def __init__(self):
        rospy.init_node('debug_monitor', anonymous=True)
        
        self._ballistic_states = {}
        self._intercept_count = 0
        self._miss_count = 0
        
        rospy.Subscriber('/missile_states', String, self._cb_missile_states)
        rospy.Subscriber('/defense/intercept_count', Int32, self._cb_intercept)
        rospy.Subscriber('/defense/miss_count', Int32, self._cb_miss)
        
        rospy.loginfo("[DebugMonitor] Initialized. Monitoring missile states...")
        
    def _cb_missile_states(self, msg):
        try:
            states = json.loads(msg.data)
            self._ballistic_states = states
            
            # Print current state
            if states:
                print("\n" + "="*70)
                print(f"[Ballistic Missiles] Count: {len(states)}")
                for name, state in states.items():
                    dist_from_launcher = math.sqrt(
                        (state['x'] - LAUNCHER_X)**2 +
                        (state['y'] - LAUNCHER_Y)**2 +
                        (state['z'] - LAUNCHER_Z)**2
                    )
                    print(f"  {name:20s} | "
                          f"pos=({state['x']:7.1f}, {state['y']:6.1f}, {state['z']:6.1f}) | "
                          f"vel=({state['vx']:6.1f}, {state['vy']:6.1f}, {state['vz']:6.1f}) | "
                          f"dist_from_launcher={dist_from_launcher:6.1f}m")
                print(f"[Stats] Intercepts: {self._intercept_count} | Misses: {self._miss_count}")
                print("="*70)
        except Exception as e:
            rospy.logwarn(f"[DebugMonitor] Error parsing states: {e}")
    
    def _cb_intercept(self, msg):
        self._intercept_count = msg.data
        rospy.loginfo(f"[DebugMonitor] ✅ INTERCEPT COUNT: {self._intercept_count}")
    
    def _cb_miss(self, msg):
        self._miss_count = msg.data
        rospy.loginfo(f"[DebugMonitor] ❌ MISS COUNT: {self._miss_count}")

if __name__ == '__main__':
    try:
        monitor = DebugMonitor()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
