# RoboNav 原生核心

目标：以cargo构建和运行LIO、观测过滤、黑白二维栅格；不需要ROS2、Nav2、RViz、colcon、/opt/ros或ROS生成代码。

MID-360官方driver2子模块和固定SDK源码、版本、配置、构建文件保持原样。官方包留作硬件接入来源，本轮不伪造官方包已能脱离ROS直接运行。

保留已有未提交/未跟踪成果：本地ROS适配器、bringup、ROS工具与依赖补丁迁入legacy/ros2，不恢复红黄绿分类。本轮不推进规划器/路径跟随。

验收：纯Cargo工作区测试/构建通过；原生程序接收带真实源时间的扫描与IMU，输出LIO和黑白栅格；Arena隔离仿真无需ROS进程跑通；官方源码前后哈希一致。
