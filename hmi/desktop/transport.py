"""Asynchronous access to the shared Kitchen API and local ROS bridges."""
import json

from PyQt5.QtCore import QObject, QTimer, QUrl
from PyQt5.QtNetwork import QNetworkAccessManager, QNetworkReply, QNetworkRequest


class Transport(QObject):
    def __init__(self, base_url, parent):
        super().__init__(parent)
        self.base_url = base_url.rstrip('/')
        self.manager = QNetworkAccessManager(self)
        self.active = set()

    def request(self, path, callback, payload=None, request_id=None, timeout=2500):
        request = QNetworkRequest(QUrl(self.base_url + path))
        request.setAttribute(QNetworkRequest.CacheLoadControlAttribute, QNetworkRequest.AlwaysNetwork)
        if payload is None:
            reply = self.manager.get(request)
        else:
            request.setHeader(QNetworkRequest.ContentTypeHeader, 'application/json')
            if request_id:
                request.setRawHeader(b'X-Request-ID', request_id.encode())
                request.setRawHeader(b'Origin', self.base_url.encode())
            reply = self.manager.post(request, json.dumps(payload).encode())

        self.active.add(reply)
        timer = QTimer(reply)
        timer.setSingleShot(True)
        timer.timeout.connect(reply.abort)

        def finished():
            timer.stop()
            self.active.discard(reply)
            try:
                data = json.loads(bytes(reply.readAll()))
                if not isinstance(data, dict):
                    data = {}
            except (ValueError, UnicodeError):
                data = {}
            error = None
            if reply.error() != QNetworkReply.NoError:
                error = data.get('error') or reply.errorString()
            reply.deleteLater()
            callback(data, error)

        reply.finished.connect(finished)
        timer.start(timeout)

    def shutdown(self):
        for reply in tuple(self.active):
            reply.finished.disconnect()
            reply.abort()
            reply.deleteLater()
        self.active.clear()
