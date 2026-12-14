# rv_description · vehículo

`models/rv_vehiculo/model.sdf`: vehículo diferencial con una cámara frontal (único sensor de navegación). La cámara es **genérica** (15 cm, 30°, 60°, 320 × 240 a 30 Hz): ajústela a su diseño y justifique los valores. Sistemas de Gazebo: `DiffDrive` (`/cmd_vel` → movimiento, `/odom`), `JointStatePublisher` y `OdometryPublisher` (pose real, solo para medir).
