https://github.com/tneurjpy-cloud/robobike
| Supported Targets | ESP32-C3 |
| ----------------- | -------- |

ROBOBIKE: Autonomous Self-Balancing Bicycle Robot  
Copyright 2026.11.05    Masayuki Tanaami      ROBOBIKEJP    Japan  

ESP-IDF components and tools paths depend on installation location  

* Control Logic
The ROBOBIKE utilizes a dual-loop control system: an outer steering PD loop and an inner roll rate feedback loop to achieve self-balancing via counter-steering.

## License
- **Educational, Research, and Personal Non-Commercial Use**: Free to use, modify, and redistribute (see `LICENSE`).
- **Commercial Use**: Requires a separate commercial license agreement. Please contact [連絡先].

## Control System Architecture

```mermaid
graph TD
    %% 目標値の入力
    In((str_target)) -- "目標値" --> Sum1((+))

    subgraph OuterLoop [外側：ステアリングPD制御]
        Sum1 -- "偏差" --> GainP[Pゲイン]
        Sum1 -- "偏差" --> Diff[微分+LPF]
        
        GainP --> Sum2((+))
        Diff --> Sum2
    end

    Sum2 -- "目標ロール速度" --> Sum3((+))

    subgraph InnerLoop [内側：ロール速度FB]
        IMU[IMU_roll実測] -. "−" .-> Sum3
        Sum3 -- "偏差" --> GainW[ロールゲイン]
        GainW -- "更新量" --> Integ["積分 & 逆操舵<br>(str_out -= 更新量)"]
    end

    %% 出力とフィードバック
    Integ --> OutP[ステアリング出力 str_out]
    OutP -. "フィードバック" .-> Sum1
    
    OutP --> Limit[リミッタ]
    Limit --> PWM((PWM出力))

    %% スタイルの設定
    style OuterLoop fill:#fdfdfd,stroke:#333
    style InnerLoop fill:#f0f7ff,stroke:#0052cc
    style Integ fill:#e1f5fe,stroke:#01579b

```
## Getting Started

This project is based on "Captive Portal Example".  
Development should be done using ESP-IDF v6.0  
Please install the ESP-IDF extension in VS-Code before building this project.  
  
* How to set up IntelliSense in VS Code:  
(1) Install the ESP-IDF Extension.  
(2) (Ctrl+Shift+P)Run the command "ESP-IDF: Add vscode configuration folder".  
(3) Perform a Build to generate necessary configuration files.  
-----------------------------------------------------------  
* Settings from menuconfig are saved to \project\sdkconfig  
* Change via menuconfig, KCONFIG Name:  
  - Flash size : 4MB  
  - Partition Table : Custom Partition Table CSV  
  - CSV file : partitions.csv  
  - configUSE_TRACE_FACILITY : checked  
  - configGENERATE_RUN_TIME_STATS : checked
  - configTICK_RATE_HZ : 100
* For debug with GDB, delete "launch.json"
  - Full Clean
  - Select Target to esp32c3 via USB JTAG
  - Select COM port, Build and flash
  - Power down the target and perform a complete system reboot.
  - OpenOCD Server, select "Eclipse CDT..."
-----------------------------------------------------------  

* Change Log  
```text
Date        CODE    DATA    Description
------------------------------------------------------------------------------------------
2026.12.15  1049    7       Chg. Refactor SPI comm., unify identifier naming conventions
2026.12.03  1048    7       Dbg: WiFi authmode, Ch.
2026.12.03  1047    6       Chg: WiFi authmode, Ch., Str. spd tune
2026.11.30  1046    6       Chg: Adjustable feedback gain tuning
2026.11.22  1045    6       Chg: Servo break-in, expanded travel range >> +-700us
2026.11.15  1044    6       Add: Inspection mode for servo importing
2026.11.10  1044    6       Chg: Fix the drift on starting, Speed-adaptive gain
2026.11.04  1043    6       Add: Check PCBA ver 06, use SPI
2026.09.27  1042    6       Add: Test mode on every reset
2026.09.13  1041    6       Dbg: Fix mobile file selection issue on OTA
2026.09.11  1040    6       Dbg: Stop servo PWM during OTA
2026.09.10  1038    6       Dbg: Accept OTA by smartphone
2026.09.02  1037    6       Chg: Captive portal handler(for iPhone)
2026.08.28  1036    6       Chg: Sleep time, minor changes for auto circling mode
2026.07.05  1033    4       Add: Data monitor and its related files.
2026.06.05  1032    4       Dbg: LED control configTICK_RATE_HZ:100
2026.05.26  1031    4       Chg: Servo PWM Rising Times. Lo-pass filter T
2026.05.19  1030    1022    Chg: Axis polarity inversion / No use GPIO Int. for Task
                            Dbg: Monitor.html  
2026.05.06  1029    1022    Chg: 3ms 1-shot soft timer -> 4ms espTimer / STR cmd Polarity +: left
                            Add: Ota, Data monitor.
                            Chg: esp-idf v5.4.1-->> v6.0.1
2026.04.07  1028    1022    Add: WiFi AP Ch. randomize
2026.03.31  1027    1021    Add: BACK cmd, SV EN Cont. heapless buffer
2026.03.20  1025    1021    Mov: GPIO definitions from servo.c to project.h
2026.03.01  1024    1021    Add: IMU data API, 
                            Dbg: Calibration
2026.02.09  1023    1021    Add: Auto circling On/Off, restore SLEEP function
2026.01.20  1022    1021    Add: Speed buttons to control UI, add only_data
2026.01.17  1021    1021    Add: Auto circling
2026.01.11  1020    1020    The 1st release
2025.12.10  1017    1015    Ex1 step: converted to float (smooth side stand movement)
2025.11.29  1016    1015    Add: Steering slide bar
2025.11.11  1014    1014    Suppress UI scaling, add adjustment items, update stop sequence
2025.10.28  1011    1011    Update: Adjustment screen
```