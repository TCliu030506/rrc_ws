# V5 扫查操作

**当前手眼标定仅生成 `.preview.txt` 预览路径，请跳过第 4 步。**

安装 Mech-Eye 相机，确认 UR 驱动已发布 `/joint_states`，机械臂保持静止。

```bash
cd ~/Lab_WS/rrc_ws
source install/setup.bash
ros2 launch ultra_scanning_system ultra_scanning_system_bringup.launch.py asm_version:=5
```

1. 点击 **初始化系统**，等待传感器和 `/robotstate` 就绪。
2. 点击 **规划扫查路径**，在弹出的点云窗口框选工件，四角留出平台区域。
3. 等终端显示 `V5 path` 且相机驱动退出后，拆下相机，保持工件位置不变。
4. 外参通过运动验证并重新生成可执行路径后，点击 **开始自动扫查**。程序自动加载 V5 重力补偿，目标接触力为 15 N。
5. 确认机械臂已停止后，点击 **退出系统**。
