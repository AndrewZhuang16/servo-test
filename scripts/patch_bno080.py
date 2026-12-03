"""为固定版本BNO080库重命名私有宏，保留其原有32字节分包行为。"""
from pathlib import Path
import re

Import("env")

# .pio是生成目录，重新安装依赖会覆盖手工修改；每次构建在这里幂等应用补丁。
# 不能用ifndef直接继承Wire的128，否则会改变原驱动每次读取的分包大小。
source_dir = (Path(env.subst("$PROJECT_LIBDEPS_DIR")) / env.subst("$PIOENV") /
              "SparkFun BNO080 Cortex Based IMU" / "src")
old_name = "I2C_BUFFER_LENGTH"
new_name = "SPARKFUN_BNO080_I2C_BUFFER_LENGTH"
for filename in ("SparkFun_BNO080_Arduino_Library.h", "SparkFun_BNO080_Arduino_Library.cpp"):
    path = source_dir / filename
    source = path.read_text()
    patched = re.sub(r"\b" + old_name + r"\b", new_name, source)
    if patched != source:
        path.write_text(patched)
        print(f"BNO080 compatibility: renamed private buffer macro in {filename}")
