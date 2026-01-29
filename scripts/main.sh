source ../devel/setup.bash
python ../src/plugins/dynamic_xml_config/main_generate.py user_config.yaml

rosrun sim_env odom_path_metrics.py &

roslaunch sim_env main.launch
