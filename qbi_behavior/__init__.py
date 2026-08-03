"""High-level QBi behaviors built on the vision + gait modules.

Without ROS2 there is no message bus, so a behavior is simply a process that
owns a camera, a gait engine and (optionally) the servo bus, and runs one
loop. That removes the IPC hop entirely: vision results reach the gait
controller as a function return, not a topic.
"""
