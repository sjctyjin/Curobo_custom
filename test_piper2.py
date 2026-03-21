import time
import sys
try:
    from piper_sdk import C_PiperInterface
except ImportError:
    sys.exit("piper_sdk not found")

print("Connecting to robot on can0 to inspect live positions (with Enable)...")
try:
    # 1. Connect
    piper = C_PiperInterface(can_name="can0", can_auto_init=True)
    piper.ConnectPort()
    
    # 2. Enable Arm (Crucial for getting real state updates?)
    print("Enabling Arm...")
    piper.EnableArm(7)
    time.sleep(1.0) # Wait for enable to take effect
    
    # Optional: We can also try piper.SearchAllMotorMaxAngleSpd() 
    # if it exists, or just piper.JointConfig(...)
    
    print("\n--- Reading live HighSpeed Motor Angles ---")
    print("Move the robot arm around to see if the values change...")
    for _ in range(20):
        # Read the message
        msg_high = piper.GetArmHighSpdInfoMsgs()
        
        # Extract motor positions
        pos1 = msg_high.motor_1.pos
        pos2 = msg_high.motor_2.pos
        pos3 = msg_high.motor_3.pos
        pos4 = msg_high.motor_4.pos
        pos5 = msg_high.motor_5.pos
        pos6 = msg_high.motor_6.pos
        
        print(f"Joint Angles (RAW): J1={pos1} J2={pos2} J3={pos3} J4={pos4} J5={pos5} J6={pos6}")
        time.sleep(0.5)
        
    print("Disabling Arm...")
    piper.DisableArm(7)

except Exception as e:
    print(f"Error during inspection: {e}")
