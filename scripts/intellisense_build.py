"""Keep the editor database in sync with the actual PlatformIO build."""
from pathlib import Path
import runpy

Import("env")

# Load before source builders are created so every compilation is recorded.
from SCons.Script import COMMAND_LINE_TARGETS
if "compiledb" not in COMMAND_LINE_TARGETS:
    env.Tool("compilation_db")

# Register after the project source builders have been created.
def configure_database(env):
    root = Path(env.subst("$PROJECT_DIR"))
    database = env.CompilationDatabase(str(root / "compile_commands.json"))
    env.AlwaysBuild(database)

    def update_editor(source, target, env):
        runpy.run_path(str(root / "scripts/update_intellisense.py"))["update"](toolchain_path=env["ENV"]["PATH"])

    env.AddPostAction(database, update_editor)
    env.Depends("$BUILD_DIR/${PROGNAME}.elf", database)

# The post script calls this after PlatformIO has built its source graph.
env.AddMethod(configure_database, "ConfigureEditorDatabase")
