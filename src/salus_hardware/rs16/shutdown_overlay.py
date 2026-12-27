"""Make the pinned SDK's SourceDriver::stop safe when invoked twice."""
from hashlib import sha256
from pathlib import Path
import sys


def generate(sdk, output):
    header = Path('source/source_driver.hpp')
    data = (sdk / 'src' / header).read_bytes()
    expected = '299898b52eaff3a87e7aec63a52e6a83d4344b752cec902228e14b16ea3e46b9'
    if sha256(data).hexdigest() != expected:
        raise ValueError('Unexpected SDK source driver revision')
    join = b'point_cloud_process_thread_.join();'
    if data.count(join) != 1:
        raise ValueError('Unexpected SDK stop implementation')
    target = output / header
    target.parent.mkdir(parents=True, exist_ok=True)
    fixed = data.replace(join, b'if (point_cloud_process_thread_.joinable()) ' + join)
    if not target.exists() or target.read_bytes() != fixed:
        target.write_bytes(fixed)


if __name__ == '__main__':
    generate(Path(sys.argv[1]), Path(sys.argv[2]))
