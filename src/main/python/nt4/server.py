import signal
import time
import ntcore

inst = ntcore.NetworkTableInstance.getDefault()
inst.startServer()

table = inst.getTable("SmartDashboard/DualSense")

# Left Trigger topics
l_mode = table.getStringTopic("Triggers/Left/Mode").publish()
l_force = table.getDoubleTopic("Triggers/Left/Force").publish()
l_start = table.getDoubleTopic("Triggers/Left/Start").publish()
l_end = table.getDoubleTopic("Triggers/Left/End").publish()

# Right Trigger topics
r_mode = table.getStringTopic("Triggers/Right/Mode").publish()
r_force = table.getDoubleTopic("Triggers/Right/Force").publish()
r_start = table.getDoubleTopic("Triggers/Right/Start").publish()
r_end = table.getDoubleTopic("Triggers/Right/End").publish()

# Haptics topics
h_type = table.getStringArrayTopic("Haptics/Type").publish()
h_mix = table.getDoubleTopic("Haptics/Mix").publish()

running = True


def handle_sigint(sig, frame):
    global running
    running = False


signal.signal(signal.SIGINT, handle_sigint)
signal.signal(signal.SIGTERM, handle_sigint)

print("Fake Robot NT4 Server running on 127.0.0.1 (Ctrl+C to stop)...")
step = 0

while running:
    if step % 3 == 0:
        # Simulate intake spin + target lock
        l_mode.set("2")   # PULSE
        l_start.set(40)
        l_end.set(180)
        l_force.set(200)

        r_mode.set("1")   # RIGID
        r_start.set(100)
        r_end.set(255)
        r_force.set(255)

        h_type.set(["intake_spin", "target_lock"])
        h_mix.set(3)      # DUCK
        print("[Step 0] Sent: PULSE (L) + RIGID (R) + DUCK haptics")

    elif step % 3 == 1:
        # Simulate vibration trigger + single haptic cue
        l_mode.set("6")   # VIBRATION
        l_start.set(20)
        l_end.set(220)
        l_force.set(160)

        r_mode.set("0")   # OFF
        r_force.set(0)

        h_type.set(["shooter_ready"])
        h_mix.set(0)      # ADD
        print("[Step 1] Sent: VIBRATION (L) + OFF (R) + ADD haptics")

    else:
        # Simulate reset / idle state
        l_mode.set("0")
        l_force.set(0)
        l_start.set(0)
        l_end.set(0)

        r_mode.set("0")
        r_force.set(0)
        r_start.set(0)
        r_end.set(0)

        h_type.set([])
        h_mix.set(0)
        print("[Step 2] Sent: ALL OFF")

    step += 1
    time.sleep(2.0)

inst.stopServer()
print("Server stopped.")
