from rclpy.qos import QoSProfile, qos_profile_sensor_data


sensor_input_qos = QoSProfile(depth=10, reliability=qos_profile_sensor_data.reliability,
                              durability=qos_profile_sensor_data.durability)
