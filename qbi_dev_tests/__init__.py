"""Bench tests and hardware probes.

Everything runnable lives here rather than in the working packages. The
six hardware-free suites (test_monitor, test_gait_engine, test_controller,
test_behaviors, test_bus_direction, test_ik_math) need no robot; the rest
(test_uart_bus, test_reply_on_wire, test_servos_hear_us, sweep_servo,
hold_bus_dir, test_joystick, test_controller_stability_probe) do.

Run them from the repo root by path:  python3 qbi_dev_tests/<name>.py
"""
