# SO-101 官方 URDF 与 STL 模型资源目录

本目录用于存放 **SO-101 (SO-ARM100)** 官方开源 URDF 描述文件与 `.stl` 三维网格文件。

## 使用说明

1. **零依赖开箱即用（默认）**：
   即使本目录尚未放入任何 `.urdf` 或 `.stl` 文件，前端也会**自动无缝加载高还原度程序化 6 轴 SO-101 几何机械臂模型**，所有关节旋转轴、折叠零位与双指平行夹爪均已与你的 ESP32-S3 真机标定零位 1:1 对齐，可直接启动使用！

2. **放入官方 URDF + STL 模型（自动优先加载）**：
   将官方仓库（如 `TheRobotStudio/SO-ARM100`）中的 URDF 文件命名为 `so101.urdf` 放入本目录（`web/public/models/so101.urdf`），并将配套的 STL 网格按 URDF 中的相对路径放入本目录（例如 `web/public/models/meshes/*.stl`）：
   ```text
   web/public/models/
   ├── so101.urdf
   └── meshes/
       ├── Base.stl
       ├── Rotation_Pitch.stl
       ├── Upper_Arm.stl
       ├── Lower_Arm.stl
       ├── Wrist_Pitch_Roll.stl
       └── Moving_Jaw.stl
   ```
   刷新网页后，`urdf-loader` 会自动检测并切换为高精度官方 STL 网格模型！

3. **网页端免拷贝一键拖拽导入**：
   你也可以直接在网页右上角点击 **「加载本地 URDF/STL」** 按钮，选择本地电脑上的 URDF + STL 文件夹即时渲染预览。
