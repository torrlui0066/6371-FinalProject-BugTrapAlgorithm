"""Exercise the shipped bridge without installing ARGoS. Remove only hardware I/O."""
from pathlib import Path
import subprocess, tempfile, sys
root=Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as temp:
    dst=Path(temp)
    code=(root/'src/bridge.hpp').read_text()
    code='\n'.join(line for line in code.splitlines() if not line.startswith('#include <argos3/') and 'argos::CCI_' not in line)
    code=code[:code.index('    void update_pose()')]+'    void update_pose() {}\n'+code[code.index('    std::pair<double, double> wheels()'):]
    a=code.index('        if (wheels_act')
    code=code[:a]+code[code.index('        return !path.empty();',a):]
    (dst/'bridge.hpp').write_text(code)
    (dst/'scene.hpp').write_bytes((root/'src/scene.hpp').read_bytes())
    exe=dst/'drive_test'
    subprocess.run(['g++','-std=c++17','-O3','-I',temp,'tests/drive_test.cpp','-o',exe],cwd=root,check=True)
    for layout in sys.argv[1:] or ['reference','rectangle','triangle']:
        subprocess.run([exe,layout],cwd=root,check=True)
