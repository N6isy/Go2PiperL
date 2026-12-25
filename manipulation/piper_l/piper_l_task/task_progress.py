"""Read append-only robot task progress without touching the control process."""
from pathlib import Path


class AppendedLines:
    """Drain new complete lines, tolerating partial writes and file rotation."""
    def __init__(self, path, *, skip_existing=False):
        self.path = Path(path)
        self.offset = self.path.stat().st_size if skip_existing and self.path.is_file() else 0
        self.pending = b''

    def drain(self):
        try:
            with self.path.open('rb') as stream:
                stream.seek(0, 2)
                size = stream.tell()
                if size < self.offset:
                    self.offset = 0
                    self.pending = b''
                stream.seek(self.offset)
                data = stream.read()
                self.offset += len(data)
        except FileNotFoundError:
            return []
        if not data:
            return []
        lines = (self.pending + data).split(b'\n')
        self.pending = lines.pop()
        return [line.decode('utf-8', errors='replace').rstrip('\r') for line in lines]


def progress_line(line):
    """Only stable human-readable progress, never sensitive frame-by-frame CAN."""
    return line.startswith(('[步骤', '[完成]', '[任务停止]', '原因：',
                            '详细日志：', '本次目录：', '目标：',
                            '目标方位：', '从正向待机', '空载夹爪初始化'))
