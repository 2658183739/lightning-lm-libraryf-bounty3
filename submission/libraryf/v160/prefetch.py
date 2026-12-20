"""Bound the bag reader's lookahead without changing stamps, order or pacing."""
import queue
import sqlite3
import threading

def rows(path, sql, depth=640):
    q = queue.Queue(maxsize=depth)
    ready = threading.Event()
    stop = threading.Event()
    def send(row):
        while not stop.is_set():
            try:
                q.put(row,timeout=.1)
                if q.full():
                    ready.set()
                return
            except queue.Full:
                ready.set()
    def read():
        try:
            db = sqlite3.connect(path.as_uri()+'?mode=ro&immutable=1',uri=True)
            try:
                for row in db.execute(sql):
                    if stop.is_set():
                        return
                    send(row)
            finally:
                db.close()
        except BaseException as e:
            send(e)
        finally:
            ready.set()
            send(None)
    t = threading.Thread(target=read,daemon=True)
    t.start()
    try:
        ready.wait()
        while True:
            row = q.get()
            if row is None:
                break
            if isinstance(row,BaseException):
                raise row
            yield row
    finally:
        stop.set()
        t.join(timeout=3)
