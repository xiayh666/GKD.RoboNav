# 本地 ROS 适配历史

此目录保存提纯前的本地ROS适配层、bringup、依赖补丁和工具，包含原有未提交/未跟踪成果。不是当前构建或运行入口，也不代表需要恢复旧红黄绿通行分类。

文件从原位置迁移，逐文件哈希见preserved-files.json；相对路径保留原文本用于历史审阅，未承诺可在归档位置直接构建。需要研究旧实现时先按manifest对应原路径理解依赖，不将旧配置覆盖回主线。

MID-360官方driver2仍在原src/livox_ros_driver2，官方SDK仍在原build/livox-vendor/Livox-SDK2；未纳入迁移或修改。根COLCON_IGNORE防止把历史ROS包误认为当前构建目标。
