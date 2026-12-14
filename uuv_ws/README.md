# AMROV in UUV Simulator (Gazebo 11): click a waypoint, the ROV goes there

    cd ../ros2_ws
    tools/start_amrov.sh mode:=uuv      # Gazebo window + control screen at http://127.0.0.1:8080   (gui:=false: no Gazebo window)
    tools/stop_amrov.sh
    tools/run_uuv_check.sh              # end-to-end test against Gazebo's true position (about 7 minutes)

On the screen: **Arm** -> set depth 1.5, **Go** -> click the map. It plans round walls and obstacles seen by the sonar.
Keys W/S A/D Q/E R/F override at any time; **STOP** holds position. Keep the screen visible: if it goes quiet the ROV holds position.

Simulation only. The Ping360 is a ray sensor (no acoustic noise or beam width) and the pool water is still.
`patches/plankton-humble.patch` holds the fixes made to Plankton. `../tools/setup.sh` downloads Plankton, applies the patch and builds this workspace.
