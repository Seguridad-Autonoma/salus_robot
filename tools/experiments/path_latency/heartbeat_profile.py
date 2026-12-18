"""Produce a disposable Polo UDP profile with quicker request loss detection."""
import argparse
from pathlib import Path

REQUEST = 'rq/path_health/evaluateRequest'
POLICY = f"""  <publisher profile_name="{REQUEST}">
    <times>
      <heartbeatPeriod><sec>0</sec><nanosec>100000000</nanosec></heartbeatPeriod>
    </times>
  </publisher>
"""


def with_heartbeat(xml):
    if xml.count('</profiles>') != 1 or REQUEST in xml:
        raise ValueError('Expected the original simulation UDP profile')
    return xml.replace('</profiles>', POLICY + '</profiles>')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    base = Path(__file__).resolve().parents[2] / 'polo' / 'fastdds_udp.xml'
    result = with_heartbeat(base.read_text())
    with args.output.open('x') as stream:
        stream.write(result)
