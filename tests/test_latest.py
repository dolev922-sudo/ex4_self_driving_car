import threading

from racelab.core.latest import LatestValue


def test_overwrite_counting():
    lv = LatestValue[int]()
    assert lv.get() is None
    lv.publish(1)
    lv.publish(2)          # 1 was never read
    assert lv.get() == 2
    lv.publish(3)
    assert lv.get() == 3
    assert lv.overwritten == 1


def test_wait_new_returns_newest_and_times_out():
    lv = LatestValue[int]()
    v, ver = lv.wait_new(0, timeout=0.01)
    assert v is None and ver == 0
    threading.Timer(0.02, lambda: lv.publish(7)).start()
    v, ver = lv.wait_new(0, timeout=1.0)
    assert v == 7 and ver == 1


def test_concurrent_publish_is_safe():
    lv = LatestValue[int]()

    def writer(base):
        for i in range(1000):
            lv.publish(base + i)

    ths = [threading.Thread(target=writer, args=(k * 10000,)) for k in range(4)]
    for t in ths:
        t.start()
    for t in ths:
        t.join()
    assert lv.version == 4000
