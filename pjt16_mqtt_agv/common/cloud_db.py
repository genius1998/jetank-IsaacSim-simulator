# -*- coding: utf-8 -*-
"""Cloud Database (Firebase Firestore) 업로더

GUI 원격 제어기가 주고받은 데이터를 Firestore 에 비동기로 올린다.
  컬렉션 commandData / sensingData  ->  문서 ID = time  ->  데이터
(교안과 같은 '컬렉션 - 문서(시간) - Data' 구조)

- firebase-admin 이 없거나 서비스 계정 키(.json)가 없으면 자동으로 꺼지고 GUI 는 그대로 동작한다.
- 업로드는 별도 스레드 + 큐로 처리해서 GUI 가 멈추지 않는다.
- 네트워크 오류 시 최대 3번 재시도 후 버리고, 실패 건수를 집계한다.
"""
import os
import time
import queue
import threading

COL_COMMAND = "commandData"
COL_SENSING = "sensingData"


def find_key(explicit=None):
    """서비스 계정 키 경로 찾기 (인자 > 환경변수 > 기본 위치)"""
    here = os.path.dirname(os.path.abspath(__file__))
    cands = [explicit, os.environ.get("PJT16_FIREBASE_KEY"),
             os.path.join(here, "..", "ssafy_embedded.json"),
             os.path.join(here, "..", "firebase_key.json"),
             os.path.expanduser("~/controller/ssafy_embedded.json")]
    for c in cands:
        if c and os.path.isfile(c):
            return os.path.abspath(c)
    return None


class FirestoreUploader(object):
    def __init__(self, key_path=None, on_status=None):
        self.on_status = on_status or (lambda ok, text: None)
        self.q = queue.Queue(maxsize=5000)
        self.ok_count = 0
        self.fail_count = 0
        self.enabled = False
        self.db = None
        self._stop = threading.Event()
        self.key_path = find_key(key_path)
        self.project_id = ""

    def start(self):
        if not self.key_path:
            self.on_status(False, "DB 꺼짐: 서비스 계정 키(.json) 없음")
            return False
        try:
            import firebase_admin
            from firebase_admin import credentials, firestore
        except ImportError:
            self.on_status(False, "DB 꺼짐: firebase-admin 미설치")
            return False
        try:
            cred = credentials.Certificate(self.key_path)
            self.project_id = cred.project_id
            try:
                app = firebase_admin.get_app("pjt16")
            except ValueError:
                app = firebase_admin.initialize_app(cred, name="pjt16")
            self.db = firestore.client(app)
        except Exception as e:
            self.on_status(False, "DB 초기화 실패: %s" % e)
            return False
        self.enabled = True
        threading.Thread(target=self._run, daemon=True).start()
        self.on_status(True, "Firestore 연결 (%s)" % self.project_id)
        return True

    def stop(self, flush_sec=3.0):
        """남은 업로드를 잠깐 기다렸다가 종료"""
        end = time.time() + flush_sec
        while self.enabled and not self.q.empty() and time.time() < end:
            time.sleep(0.1)
        self._stop.set()

    def request_upload(self, collection, data):
        if not self.enabled:
            return
        try:
            self.q.put_nowait((collection, dict(data)))
        except queue.Full:
            self.fail_count += 1

    def _run(self):
        while not self._stop.is_set():
            try:
                col, data = self.q.get(timeout=0.5)
            except queue.Empty:
                continue
            doc_id = str(data.get("time", time.time())).replace("/", "-")
            for attempt in range(3):
                try:
                    self.db.collection(col).document(doc_id).set(data)
                    self.ok_count += 1
                    break
                except Exception as e:
                    if attempt == 2:
                        self.fail_count += 1
                        self.on_status(False, "업로드 실패(%s): %s" % (col, e))
                    else:
                        time.sleep(1 + attempt)
