"""Small direct client for the on-board console. Never replay a POST."""

import http.client
import json
import uuid
from urllib.parse import quote, urlencode, urlsplit


class Client:
    def __init__(self, address, timeout=4):
        if not isinstance(address, str) or not address.strip():
            raise ValueError('请用 --car 主机[:端口] 指定车辆，或设置 map_anno/car.json')
        url = urlsplit(address if '://' in address else 'http://' + address)
        if (url.scheme not in ('http', 'https') or not url.hostname or url.username is not None
                or url.path not in ('', '/') or url.query or url.fragment or url.port == 0):
            raise ValueError('车辆地址格式：主机[:端口]，默认 8088')
        self.host = url.hostname
        self.port = url.port or (443 if url.scheme == 'https' else 8088)
        host = f'[{self.host}]' if ':' in self.host else self.host
        self.base = f'{url.scheme}://{host}:{self.port}'
        self.transport = http.client.HTTPSConnection if url.scheme == 'https' else http.client.HTTPConnection
        self.timeout = timeout
        self.driver = 'rcc-' + uuid.uuid4().hex

    def get(self, path, **params):
        return self._request('GET', path, params)

    def post(self, path, **params):
        return self._request('POST', path, params)

    def post_json(self, path, body, **params):
        return self._request('POST', path, params, json.dumps(body, allow_nan=False).encode())

    def _request(self, method, path, params, body=None):
        # racecar_web._q uses unquote, not unquote_plus: spaces must be %20.
        query = urlencode({k: v for k, v in params.items() if v is not None}, quote_via=quote)
        headers = {'X-Drive-Client': self.driver}
        if body is not None:
            headers['Content-Type'] = 'application/json'
        conn = self.transport(self.host, self.port, timeout=self.timeout)
        try:
            conn.request(method, path + ('?' + query if query else ''), body, headers)
            response = conn.getresponse()
            data = json.loads(response.read())
        except (OSError, http.client.HTTPException, ValueError) as exc:
            raise RuntimeError(f'{method} {self.base}{path} 未获有效响应：{exc}') from exc
        finally:
            conn.close()
        if not isinstance(data, dict):
            raise RuntimeError(f'{path} 返回格式错误')
        if not 200 <= response.status < 300 or data.get('ok') is False:
            detail = data.get('msg') or data.get('error') or response.reason
            raise RuntimeError(f'{path} ({response.status}): {detail}')
        return data
