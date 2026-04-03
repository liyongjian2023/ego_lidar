roslaunch fast_lio mapping_with_driver.launch & sleep 6;
roslaunch px4ctrl run_ctrl.launch & sleep 2;
wait;
