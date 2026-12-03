"""Run after `pio run -t compiledb` to expand GCC include flags for VS Code."""
import json
from pathlib import Path
import shlex
import shutil

ROOT = Path(__file__).resolve().parents[1]


def expand_response(args, directory):
    result = []
    for arg in args:
        if arg.startswith('@'):
            path = Path(arg[1:])
            if not path.is_absolute():
                path = directory / path
            result.extend(expand_response(shlex.split(path.read_text()), directory))
        else:
            result.append(arg)
    return result


def update(toolchain_path=None):
    entries = json.loads((ROOT / 'compile_commands.json').read_text())
    for entry in entries:
        args = expand_response(entry.get('arguments') or shlex.split(entry['command']),
                               Path(entry['directory']))
        compiler = shutil.which(args[0], path=toolchain_path)
        if compiler:
            args[0] = compiler
        normalized = []
        prefix = ''
        i = 0
        while i < len(args):
            arg = args[i]
            if arg == '-iprefix':
                prefix = args[i + 1]
                i += 2
            elif arg in ('-iwithprefixbefore', '-iwithprefix'):
                normalized.extend(['-I', prefix + args[i + 1]])
                i += 2
            else:
                normalized.append(arg)
                i += 1
        # IntelliSense has no Xtensa mode. Prevent the macOS host emulation
        # from selecting Mach-O branches in ESP-IDF headers. Editor database only.
        normalized.extend(['-U__APPLE__', '-U__MACH__'])
        entry.pop('command', None)
        entry['arguments'] = normalized
    
    output = ROOT / '.vscode' / 'compile_commands.json'
    output.write_text(json.dumps(entries, indent=2) + '\n')
    print(f'Updated {output}')


if __name__ == "__main__":
    update()
