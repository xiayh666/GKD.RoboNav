# 非主线实验

`route_sac.py`、`sac_training/` 和 `models/sac-*` 是保留的强化学习实验；当前 `route_dispatch.py` 禁用 SAC，导航主线使用 MPPI。`dynamic_obstacles.py` 和 `dynamic_risk.py` 是未接入当前导航链的动态预测实验。

`test_route_sac.py` 和 `test_dynamic_risk.py` 包含针对旧接入方式的测试，当前会失败，不能作为主线回归；重新接入相关功能时应同步更新测试与安全契约。
