File Name --> FSM name --> Module Name



&#x20; 1. 02\_lpddr4\_wdp\_apb\_jtag.sv --> TAP controller State Machine (Write data path) --> module: lpddr4\_wdp\_jtag

&#x20; 2. 03\_lppdr4\_rdp\_jtag.sv --> TAP controller State Machine (Read data path) --> module:lpddr4\_rdp\_jtag

&#x20; 3. 04\_lppdr4\_rdp\_datapath.sv --> DQS gate FSM --> module: lpddr4\_dqs\_gate

&#x20; 4. 04\_lpddr4\_wdp\_ser.sv --> DQS generator FSM --> module: lpddr4\_dqs\_gen

&#x20; 5. lpddr4\_jtag\_tap.sv --> TAP state Machine 

&#x20; 6. lpddr4\_phy\_datapath.sv --> DQS generator FSM --> module: name:lpddr4\_write\_path 

&#x20; ~~7. lpddr4\_phy\_init\_fsm.sv --> PHY init FSM~~

&#x20; 8. lpddr4\_phy\_submodules.sv --> ZCAL FSM --> module: lpddr4\_zq\_cal

&#x20; 9. lpddr4\_phy\_submodules.sv --> DLL CTRL FSM --> module: lpddr4\_dll\_ctrl

&#x20; ~~10. lpddr4\_phy\_training.sv --> MRW Engine FSM --> module: lpddr4\_mrw\_engine~~

&#x20; ~~11. lpddr4\_phy\_training.sv --> MRW Sequencer FSM --> module: lpddr4\_mrw\_sequencer~~

&#x20; ~~12. lpddr4\_phy\_training.sv --> EYE Analyze FSM --> module: lpddr4\_eye\_analyzer~~

&#x20; ~~13. lpddr4\_phy\_training.sv --> Sweep Controller FSM --> module: lpddr4\_sweep\_ctrl~~

&#x20; ~~14. lpddr4\_phy\_training.sv --> Training FSM --> module: lpddr4\_training\_top~~







