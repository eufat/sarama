# SPDX-License-Identifier: GPL-3.0-only
"""Exercise the packaged HTML offline using a real WebGL2 context."""

from pathlib import Path
import os
from playwright.sync_api import sync_playwright

with sync_playwright() as pw:
    browser = pw.chromium.launch(
        executable_path=os.environ.get("CHROMIUM"),
        args=["--enable-unsafe-swiftshader", "--use-angle=swiftshader"],
    )
    page = browser.new_page()
    page.context.set_offline(True)
    problems = []
    page.on("pageerror", lambda error: problems.append(str(error)))
    page.goto(Path("viewer/sarama.html").resolve().as_uri())
    assert page.evaluate("!!gl && gl.getProgramParameter(prog,gl.LINK_STATUS)")
    for key in ["full", "openD", "apart", "stepsBtn"]:
        page.locator("#" + key).click()
        sel = {"full": "motion", "apart": "focusPart", "stepsBtn": "stepList"}.get(key)
        if sel:
            n = page.locator("#" + sel + " option").count()
            assert n == {"motion": 12, "focusPart": 7, "stepList": 12}[sel], (sel, n)
            for i in range(n):
                page.select_option("#" + sel, index=i)
                assert page.evaluate("gl.getError()===0")
        assert not problems, problems
    browser.close()
print("WebGL2 viewer passed offline.")
