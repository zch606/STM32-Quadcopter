# V8 与故障工具发布验收

- [√] 对照基线核对固件差异，保留仓库内驱动及许可。
- [√] Keil Target 1 重编译，0 错误，1 个原厂 SetSysClock 未使用警告。
- [√] 30 项通信测试、13 项故障维护模拟测试和离线日志解析通过。
- [-] 未进行烧录、实物擦除或飞行验收。

在 Windows 仓库根目录按 README 完成编译，保留 Objects/project8.axf。使用 Python 3.10+ 和 PATH 中的 MinGW GCC 执行以下离线测试。

```powershell
python -B -X utf8 -m unittest discover -s "helloagents/tests" -p "ano*test.py"
python -B -X utf8 helloagents/tests/fault_clear_test.py
python -B -X utf8 helloagents/tests/fault_log_test.py
```
