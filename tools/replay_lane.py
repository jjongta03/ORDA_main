"""녹화(.db3)로 차선 인식을 시험합니다. ROS가 없어도 됩니다. (numpy, opencv 필요)

사용: python tools/replay_lane.py bags/<녹화폴더> [결과.mp4]
"""
from pathlib import Path
import sqlite3
import struct
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'hanyang_finals'))
from hanyang_finals.lane import LaneTracker, draw, pursuit_angle  # noqa: E402


def frames(folder, topic='/camera/image_raw'):
    for path in sorted(Path(folder).glob('*.db3')):
        db = sqlite3.connect(path)
        for stamp, data in db.execute(
                'select m.timestamp, m.data from messages m join topics t on m.topic_id = t.id '
                'where t.name = ? order by m.timestamp', (topic,)):
            at = 12                                             # CDR 헤더 4 + stamp 8
            at += 4 + struct.unpack_from('<I', data, at)[0]     # frame_id
            at += -(at - 4) % 4
            height, width, size = struct.unpack_from('<III', data, at)
            if data[at + 12:at + 11 + size] != b'bgr8':
                raise ValueError('bgr8 영상만 지원합니다')
            yield stamp / 1e9, np.frombuffer(data[-height * width * 3:], np.uint8).reshape(height, width, 3)
        db.close()


def main():
    folder = sys.argv[1]
    output = sys.argv[2] if len(sys.argv) > 2 else None
    tracker, writer, log, first = LaneTracker(), None, [], None
    for stamp, image in frames(folder):
        first = stamp if first is None else first
        begin = time.perf_counter()
        ok = tracker.update(image)
        elapsed = time.perf_counter() - begin
        angle = pursuit_angle(tracker.lane, 0.65, 0.27, 0.35)
        log.append((stamp - first, ok, tracker.confidence, *tracker.lane, angle, elapsed))
        if output:
            if writer is None:
                writer = cv2.VideoWriter(output, cv2.VideoWriter_fourcc(*'mp4v'), 20, image.shape[1::-1])
            writer.write(draw(image, tracker, f'{len(log) - 1} {stamp - first:.1f}s {"OK" if ok else "LOST"} '
                                              f'conf={tracker.confidence:.2f} wheel={angle:+.0f}deg'))
    if writer:
        writer.release()
    log = np.array(log, float)
    print(f'프레임 {len(log)}장, 인식 {log[:, 1].mean():.1%}, 처리 시간 중앙값 {np.median(log[:, 7]) * 1000:.1f} ms')
    lost = log[log[:, 1] == 0, 0]
    print('놓친 시각(초):', ' '.join(f'{t:.1f}' for t in lost) or '없음')
    return log


if __name__ == '__main__':
    main()
