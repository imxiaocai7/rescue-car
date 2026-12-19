"""Package existing audited model/capture files; no devices, installs or conversion."""

import argparse
import ast
import hashlib
import json
from pathlib import Path
import zipfile

ROOT = Path(__file__).resolve().parents[2]


def digest(data):
    return hashlib.sha256(data).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    pc = ROOT / 'software/pc'
    files = {}
    pending, visited = ['view_openmv_usb'], set()
    while pending:
        module = pending.pop()
        if module in visited:
            continue
        visited.add(module)
        path = pc / (module + '.py')
        data = path.read_bytes()
        files[path.relative_to(ROOT).as_posix()] = data
        for node in ast.walk(ast.parse(data)):
            imports = ([node.module] if isinstance(node, ast.ImportFrom) else
                       [a.name for a in node.names] if isinstance(node, ast.Import) else [])
            for name in imports:
                if name and (pc / (name + '.py')).is_file():
                    pending.append(name)
    export = ROOT / 'runs/rescue/x5_preparation_20261030/export_v3'
    parity = json.loads((export / 'parity.json').read_text(encoding='utf-8'))
    if not parity['active_head_preserved'] or not parity['source_weights_unchanged']:
        raise ValueError('model export has not preserved baseline')
    weights = (ROOT / 'runs/rescue/prototype_yolo26n_cpu_v1/weights/best.pt').read_bytes()
    if digest(weights) != parity['source_weights_sha256']:
        raise ValueError('baseline weights changed')
    files['models/best.pt'] = weights
    for name in ('decoded_float.onnx', 'x5_raw_float.onnx'):
        data = (export / name).read_bytes()
        contract = next(item for item in parity['contracts'].values() if Path(item['path']).name == name)
        if digest(data) != contract['sha256']:
            raise ValueError(f'export hash mismatch: {name}')
        files['models/' + name] = data
    mapping = {
        'software/openmv/usb_preview.py': ROOT / 'software/openmv/usb_preview.py',
        'model_evidence/parity.json': export / 'parity.json',
        'model_evidence/rescue_classes.json': pc / 'rescue_classes.json',
        'model_evidence/MODEL_PREPARATION_REPORT.md': ROOT / 'software/x5/MODEL_PREPARATION_REPORT.md',
        'README_X5_MIGRATION.md': ROOT / 'software/x5/X5_VISION_MIGRATION.md',
    }
    files.update({name: path.read_bytes() for name, path in mapping.items()})
    checksums = {name: digest(data) for name, data in sorted(files.items())}
    files['SHA256SUMS'] = ''.join(f'{sha}  {name}\n' for name, sha in checksums.items()).encode()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(args.output, 'x', compression=zipfile.ZIP_DEFLATED) as archive:
        for name, data in sorted(files.items()):
            archive.writestr(name, data)
    with zipfile.ZipFile(args.output) as archive:
        if archive.testzip() is not None or any(digest(archive.read(name)) != sha for name, sha in checksums.items()):
            raise ValueError('archive verification failed')
    print(json.dumps({'archive': str(args.output.resolve()), 'bytes': args.output.stat().st_size,
                      'sha256': digest(args.output.read_bytes()), 'files': len(files),
                      'local_python_modules': len(visited), 'board_validated': False,
                      'contains_bpu_bin': False}, ensure_ascii=False))


if __name__ == '__main__':
    main()
