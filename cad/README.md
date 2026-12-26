# Workmate CAD 源文件

本目录为 Workmate 机械臂结构 CAD 源文件（来自坚果云同步目录）：

- `Workmate.FCStd`：整机 FreeCAD 模型
- `Workmate_圆筒.FCStd`：圆筒结构 FreeCAD 模型
- `WorkmateAssembly.FCStd`：装配模型（依赖上面的零件文件）
- `Workmate-*.3mf`、`Workmate.3mf`、`assemble-*.3mf`：3D 打印切片/装配用模型
- `step/`：由 FreeCAD 导出的 STEP / STL 文件（机器人运行使用的网格以 `src/workmate_description/meshes/` 和 `config/urdf/` 为准）
- `respeaker/`、`舵机/`：外购件（ReSpeaker 麦克风阵列、总线舵机及支架）的 STEP 模型

使用 [FreeCAD](https://www.freecad.org/) 打开 `.FCStd` 文件进行编辑。
