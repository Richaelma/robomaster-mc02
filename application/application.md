# Application

`Core/Src/main.c` 初始化板载外设后调用 `RobotInit()`。应用入口依次初始化 BSP、手操、裁判、底盘和四个 FreeRTOS 任务。整车任务每次先运行 `RobotCMDTask()`，再运行 `ChassisTask()`。两者通过 Message Center 的 `chassis_cmd` 和 `chassis_feed` 交换数据。

板载接口、底盘几何和待实测配置见 [robot_def.h](robot_def.h)。调度及默认固件状态见 [当前系统架构](../.Doc/SYSTEM_ARCHITECTURE.md)。跃鹿双板应用说明可在 Git 历史中查看。
