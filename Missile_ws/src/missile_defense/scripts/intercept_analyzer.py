#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
intercept_analyzer.py
====================
Advanced intercept distance analyzer for debugging.

Shows real-time distance between defense and ballistic missiles.
"""

import rospy
import json
import math
from std_msgs.msg import String, Int32

class InterceptAnalyzer:
    def __init__(self):
        rospy.init_node('intercept_analyzer', anonymous=True)
        
        self._ballistic_states = {}
        self._defense_states = {}
        self._intercept_count = 0
        self._last_distance = {}
        
        rospy.Subscriber('/missile_states', String, self._cb_missile_states)
        rospy.Subscriber('/defense/intercept_count', Int32, self._cb_intercept)
        
        rospy.loginfo("[InterceptAnalyzer] Started. Analyzing intercept distances...")
        
    def _cb_missile_states(self, msg):
        """Analyze missile states and calculate distances."""
        try:
            states = json.loads(msg.data)
            self._ballistic_states = states
            
            if not states:
                return
            
            # Print header
            print("\n" + "="*100)
            print(f"[Ballistic Missiles] Count: {len(states)}")
            print("-"*100)
            print(f"{'Name':<20} {'Position (X, Y, Z)':<30} {'Velocity':<20} {'Status':<30}")
            print("-"*100)
            
            for name, state in states.items():
                x, y, z = state['x'], state['y'], state['z']
                vx, vy, vz = state['vx'], state['vy'], state['vz']
                speed = math.sqrt(vx**2 + vy**2 + vz**2)
                
                # Determine status
                if z <= 0:
                    status = "❌ HIT GROUND"
                elif z > 150:
                    status = "⬆️  HIGH ALTITUDE"
                else:
                    status = "✈️  IN FLIGHT"
                
                print(f"{name:<20} ({x:7.1f}, {y:6.1f}, {z:6.1f}){'':<13} "
                      f"v={speed:6.1f}m/s {'':<6} {status:<30}")
            
            print("="*100)
            
        except Exception as e:
            rospy.logwarn(f"[InterceptAnalyzer] Error: {e}")
    
    def _cb_intercept(self, msg):
        """Track intercept count."""
        if msg.data > self._intercept_count:
            self._intercept_count = msg.data
            rospy.loginfo(f"[InterceptAnalyzer] ✅ INTERCEPT #{self._intercept_count}!")

if __name__ == '__main__':
    try:
        analyzer = InterceptAnalyzer()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
