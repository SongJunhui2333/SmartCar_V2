"""Preview or restore the exact sources saved before the continuous-ring trial."""
import argparse
import hashlib
import json
import zipfile
from datetime import datetime, timezone, timedelta
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply', action='store_true', help='restore after saving current source bytes')
    args = parser.parse_args()
    folder = Path(__file__).resolve().parent
    root = folder.parents[2]
    archive_path = folder / 'ring_before_continuous_20261110.zip'
    expected = {
        'demo/user/src/main.c', 'demo/code/track_elements.c', 'demo/code/track_elements.h',
        'demo/code/track_elements_config.h', 'demo/code/vofa_tuning.c',
        'demo/mdk/tests/track_elements_test.c', 'demo/mdk/tests/direct_turn_test.py',
        'demo/mdk/tests/README.md',
    }
    with zipfile.ZipFile(archive_path) as archive:
        manifest = json.loads(archive.read('manifest.json'))
        if set(manifest) != expected:
            raise RuntimeError('Unexpected backup file list')
        payload = {name: archive.read(name) for name in manifest}
    current = {}
    for name, data in payload.items():
        if hashlib.sha256(data).hexdigest() != manifest[name]:
            raise RuntimeError('Backup checksum mismatch: ' + name)
        target = (root / name).resolve()
        target.relative_to(root.resolve())
        current[name] = target.read_bytes()
        changed = current[name] != data
        print(('RESTORE ' if changed else 'SAME    ') + name)
    if not args.apply:
        print('Preview only; no files changed. Add --apply to restore, then rebuild in Keil.')
        return
    stamp = datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%d_%H%M%S')
    saved_path = folder / ('ring_trial_before_restore_' + stamp + '.zip')
    with zipfile.ZipFile(saved_path, 'x', compression=zipfile.ZIP_DEFLATED) as saved:
        for name, data in current.items():
            saved.writestr(name, data)
    # Detect changes made while the current-version backup was being written.
    for name, data in current.items():
        if (root / name).read_bytes() != data:
            raise RuntimeError('Source changed during restore preparation: ' + name)
    for name, data in payload.items():
        (root / name).write_bytes(data)
    print('Restored previous sources. Current-version backup: ' + str(saved_path))
    print('Rebuild target nor_sdram_zf_dtcm before flashing. No Git index or hardware changes made.')


if __name__ == '__main__':
    main()
