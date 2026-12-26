import pytest
from fastapi.testclient import TestClient

from motor_lab.api import create_app

PROJECT = "0123456789abcdef0123456789abcdef"


@pytest.mark.parametrize(
    "path",
    [
        "/",
        f"/projects/{PROJECT}",
        f"/projects/{PROJECT}/map",
        f"/projects/{PROJECT}/runs/{PROJECT}",
    ],
)
def test_every_page_address_serves_the_app(tmp_path, path):
    frontend = tmp_path / "dist"
    (frontend / "assets").mkdir(parents=True)
    (frontend / "index.html").write_text("<div id=root></div>", encoding="utf-8")
    response = TestClient(create_app(tmp_path / "outputs", frontend)).get(path)
    assert response.status_code == 200
    assert response.text == "<div id=root></div>"
