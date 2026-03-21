import time
from pyagxrobots.pysdkugv import ScoutBase

def main():
    # 1. 初始化 (請依據您的設定傳入 channel)
    scout = ScoutBase(channel="can2") 
    
    # 2. 啟動控制模式
    scout.EnableCAN()
    time.sleep(0.1) # 給系統一點時間反應
    
    print("--- 啟動動力測試 (持續 1 秒) ---")
    
    try:
        # 3. 發送運動指令：線速度 0.1 m/s (慢速前進)，不轉向
        scout.SetMotionCommand(linear_vel=0.1, angular_vel=0.0)
        
        # 4. 在運動期間讀取數據
        start_time = time.time()
        while time.time() - start_time < 1.0:
            # 讀取當前電壓
            voltage = scout.GetBatteryVoltage()
            
            # 讀取馬達數據 (Scout 2.0 有 4 個馬達)
            # 註：SDK 內部通常會將數據對應到 ScoutActuator1~4 屬性
            print(f"[{time.time():.2f}] 總電壓: {voltage}V")
            
            # 這裡我們用迴圈讀取四個馬達的狀態
            # 根據 SDK 慣例，物件名稱可能是 ScoutActuator1, 2, 3, 4
            motors = [scout.ScoutActuator1, scout.ScoutActuator2, 
                      scout.ScoutActuator3, scout.ScoutActuator4]
            
            for i, motor in enumerate(motors, 1):
                # 這裡讀取馬達 V2 版本的詳細指標
                print(f"  輪 {i}: {motor.rpm()} RPM | 電流: {motor.current()}A | 馬達溫: {motor.motor_temp()}℃")
            
            time.sleep(0.2) # 每 0.2 秒刷新一次數據

    except Exception as e:
        print(f"發生錯誤: {e}")
        
    finally:
        # 5. 務必發送停止指令
        print("--- 測試結束，停止馬達 ---")
        scout.SetMotionCommand(linear_vel=0.0, angular_vel=0.0)

if __name__ == "__main__":
    main()