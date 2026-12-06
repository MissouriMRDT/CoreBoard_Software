# Core Board Software
## Overview
Main software functions & loop for the 2026 Core Board. This board handles any micsellaneous tasks not handled by other boards, such as gimbal control, LED displays, and fan control. This board also currently supports needed actuation for the autonomy head.

## Architecture
%%{init: {'flowchart': {'curve': 'stepBefore', 'padding': 24, 'nodeSpacing': 30, 'rankSpacing': 40}}}%%
flowchart LR
    subgraph LeftExt[" "]
        direction TB
        VIN["<br/>&nbsp;Voltage In&nbsp;<br/>&nbsp;"]
        TEMP["<br/>&nbsp;&nbsp;&nbsp;Temp&nbsp;&nbsp;&nbsp;<br/>Sensor<br/>&nbsp;"]
    end
    subgraph CenterCol[" "]
        direction TB
        subgraph TopExt[" "]
            direction LR
            FANS["<br/>&nbsp;&nbsp;&nbsp;&nbsp;Fans&nbsp;&nbsp;&nbsp;&nbsp;<br/>&nbsp;"]
            LIGHTING["<br/>&nbsp;&nbsp;Lighting&nbsp;&nbsp;<br/>&nbsp;"]
        end

        subgraph Enclosure[" "]
            direction TB
            MCU["<br/><br/>&nbsp;&nbsp;&nbsp;Microcontroller&nbsp;&nbsp;&nbsp;<br/><br/>&nbsp;"]
            TEST_BTN["<br/>&nbsp;Test Buttons&nbsp;<br/>&nbsp;"]
        end
    end

    subgraph RightExt[" "]
        direction TB
        DISPLAY["<br/>&nbsp;&nbsp;&nbsp;State&nbsp;&nbsp;&nbsp;<br/>Display<br/>&nbsp;"]
        GIMBAL["<br/>&nbsp;&nbsp;Gimbal&nbsp;&nbsp;<br/>Motors<br/>&nbsp;"]
    end

    VIN --> MCU

    TEMP --> MCU
    TEST_BTN --> MCU

    MCU --> FANS
    MCU --> LIGHTING
    MCU --> DISPLAY
    MCU --> GIMBAL

    classDef largeBox fill:#ffffff,stroke:#333333,stroke-width:1.5px,font-size:18px,color:#111111
    classDef medBox fill:#ffffff,stroke:#333333,stroke-width:1.5px,font-size:16px,color:#111111

    class MCU largeBox
    class VIN,TEMP,FANS,LIGHTING,TEST_BTN,DISPLAY,GIMBAL medBox

    style Enclosure fill:#ffffff,stroke:#222222,stroke-width:3px
    style LeftExt fill:transparent,stroke:none
    style CenterCol fill:transparent,stroke:none
    style TopExt fill:transparent,stroke:none
    style RightExt fill:transparent,stroke:none

    linkStyle 0 stroke:#c0392b,stroke-width:2px
    linkStyle 1,2 stroke:#2980b9,stroke-width:2px
    linkStyle 3,4,5,6 stroke:#27ae60,stroke-width:2px


## Software Requirements
- Core board software shall support sending temperature sensor telemetry to basestation through RoveComm every second.
- Core board software shall support sending Smoco telemetry to basestation through RoveComm every second, including limit switches
- Core board software shall support sending autonomy gripper telemetry to basestation through RoveComm every second.
- Core board software shall support receiving gimbal actuation commands from basestation through RoveComm. 
- Core board software shall support receiving state display & lighting commands from basestation through RoveComm.
- Core board software shall support receiving fan speed commands from basestation through RoveComm.
    - This should override temperature-controlled fan speeds
- Core board software shall periodically read internal temperature data and set fan speeds accordingly via a PWM signal
- Core board shall support measuring internal core temperatures using a temperature sensor every half-second.
- Core board software shall support any and all actuation through board buttons & the rotary encoder. 
    - This should override RoveComm commands 
- Core board software shall support Smoco control for the actuated mast & autonomy head.
- Core board software shall have a heartbeat indicator to show software is still running. 
- Core board software shall support a watchdog timer to disable all actuation when basestation signal is lost
- Core board software shall have LED indicators to show servo actuation. 

## Major Components and Interfaces
- Gimbal Actuation 
    - The core of our rover will have 2 gimbal masts, and another camera attached to signal masts at the back of the rover. Each camera at these points will have two servos to control their camera’s pan and tilt. Additionally, the second gimbal mast will be extendable, requiring a Smoco interfaced with to be controlled. 
    - 6 of these gimbal servos will need to be controlled using a PWM signal, with the extending motor being CAN communication 
    - These motors will also be controlled using buttons, so be sure to allow for forward and backward movement for every servo. 
- Temperature Sensor & Fans 
    - Core board will be in charge of measuring internal ambient temperature and adjusting fan speeds as necessary.
    - The specific type of temperature is a thermocouple, and will output a set voltage based on the temperature. You must map this value to a given temperature based on that thermocouple's datasheet.
    - Fans will be controlled via PWM as well, but you will have to test what pulse length will give what speed. 
    - The rover should always try to stay under 60 degrees Celsius whenever possible, but fans should not always be set to full blast when they are powered to conserve energy and should be ramped up based on measured temperature. This can be done by adjusting the PWM signal sent to them in software 
    - Temperature will also need to be communicated to basestation via RoveComm telemetry every few seconds to allow monitoring.
- Lighting 
    - Core board will control both an external state display for task and an internal light strip to help members see what they are working on.
    - You must control these LED displays via a PWM signal from Core Board.
    - Special functions should be written to allow custom displays, if necessary. This is used mainly during PR events, but is helpful to use as a main display control to ensure it works properly. (especially with neopixel-like addressable LEDs)
    - The state display must have several different main modes based on the current task:
        - Off; the state display is off
        - TeleOperation; the rover is currently being manually driven. This will be shown with a solid blue 
        - Autonomy; the rover is currently in autonomous mode. This will be shown with a solid red 
        - ReachedGoal; the rover has completed its current autonomous task. This will be shown with a blinking green 
    - You of course are welcome to add more modes if you would like, but these four are the only necessary ones 
    - In addition to the state display, there will be a lighting strip along the inside rim of the frame so that we can easily work on the rover in the dark. And for coolness. 
    - The default color and brightness will be chosen by you based on what you think looks the best but could also be controlled by basestation. Do not run these at full brightness, as that will stress the buck converter on core board

## Points of Contact
Lucas Boeyink - Core Electrical Embedded Member
Matthew Reed - Core Electrical Embedded Member
Braden Compton - Core Electrical Hardware Member
Saadiya Topiwala - Core Electrical Hardware Member
Aryan Tokachichu - Core Electrical Hardware Member
Blaydn Buckwalter – Core Electrical Lead

## Stakeholders
William Grove – Electrical Architect
Blaydn Buckwalter – Core Electrical Lead
Jack Clark – Core Mechanical Lead
Marshall Reinkemeyer – Basestation Lead & telemetry stakeholder 