import time
import sys
try:
    from piper_sdk import C_PiperInterface
except ImportError:
    sys.exit("piper_sdk not found")

# Let's try to connect briefly to get a REAL message object
print("Connecting to robot on can0 to inspect message structure...")
try:
    piper = C_PiperInterface(can_name="can0", can_auto_init=True)
    piper.ConnectPort()
    time.sleep(1.0) # wait for message
    
    # Try high speed
    msg_high = piper.GetArmHighSpdInfoMsgs()
    print("\n--- High Speed Message ---")
    print("msg_high type:", type(msg_high))
    print("msg_high attributes:", dir(msg_high))
    if hasattr(msg_high, 'motor_1'):
        print("motor_1 attributes:", dir(msg_high.motor_1))
        
    # Try low speed
    msg_low = piper.GetArmLowSpdInfoMsgs()
    print("\n--- Low Speed Message ---")
    print("msg_low type:", type(msg_low))
    print("msg_low attributes:", dir(msg_low))
    if hasattr(msg_low, 'motor_1'):
        print("motor_1 attributes:", dir(msg_low.motor_1))
        if hasattr(msg_low.motor_1, 'foc_status'):
            print("foc_status attributes:", dir(msg_low.motor_1.foc_status))

except Exception as e:
    print(f"Error during inspection: {e}")
