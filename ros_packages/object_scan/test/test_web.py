"""The guide page: state, picture and buttons over HTTP."""
import json
from urllib.request import Request, urlopen

from object_scan import config, web
from object_scan.guide import ScanGuide
from object_scan.sources import SyntheticSource


def test_page_state_frame_and_actions(tmp_path):
    cfg = config.load(None, {"web": {"port": 0}})
    guide = ScanGuide(cfg, tmp_path)
    src = SyntheticSource()
    guide.update(src.render(0, 0, 0, False))
    srv = web.serve(guide, "127.0.0.1", 0)
    base = f"http://127.0.0.1:{srv.server_port}"
    try:
        page = urlopen(base + "/").read().decode()
        assert "Object scan" in page
        st = json.loads(urlopen(base + "/state").read())
        assert st["step"] == "table" and st["views_needed"] == 8
        assert urlopen(base + "/frame.jpg").read()[:2] == b"\xff\xd8"
        req = Request(base + "/action", data=json.dumps({"name": "name", "value": "Isento mug"}).encode(),
                      headers={"Content-Type": "application/json"}, method="POST")
        assert json.loads(urlopen(req).read())["name"] == "Isento mug"
    finally:
        srv.shutdown()
