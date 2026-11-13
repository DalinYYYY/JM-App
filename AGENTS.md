# 项目约定

- 方案、分析、测试说明、实施记录等文档统一放在仓库根目录的 `.doc/` 下，按主题选择现有子目录。
- 除非用户明确要求，不要在 `User/` 源码目录中新建这类文档。
- 上位机每次发布递增软件版本；只发布 Windows 单文件 EXE，按 `软件名_版本_Windows-x64.exe` 命名，所有版本统一输出到 `User/Tools/pyqt_gui/dist/windows/`，不再生成 DEB、双平台目录或 ZIP。发布使用 `User/Tools/pyqt_gui/packaging/build_release.ps1` 统一入口，递增一次版本并完成 Windows 构建。
- 配置参数用于掉电保存；版本、统计计数和固件维护的状态对上位机只读。`softstart_valid` 是用户可写的缓启动配置选择标志：0 使用固件默认，1 使用配置表中的缓启动参数。配置写入、批量写入、导入及单项恢复默认都应遵守权限。
