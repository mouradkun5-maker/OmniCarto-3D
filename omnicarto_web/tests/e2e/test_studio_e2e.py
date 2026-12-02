"""Playwright Headless Browser Full E2E Regression, Screenshot Capture & 60s WebGL Stress Test."""

from __future__ import annotations

import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Dict, List

import httpx
import pytest
from playwright.sync_api import Browser, Page, sync_playwright

REPO_ROOT = Path(__file__).resolve().parents[3]
SCREENSHOT_DIR = REPO_ROOT / "docs" / "screenshots"
CHROME_BIN = shutil.which("google-chrome") or shutil.which("chromium") or shutil.which("chromium-browser")
STUDIO_PORT = 8080
BASE_URL = f"http://127.0.0.1:{STUDIO_PORT}"


def _wait_server_ready(url: str, timeout_sec: float = 15.0) -> None:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        try:
            r = httpx.get(f"{url}/api/system/status", timeout=1.0)
            if r.status_code == 200:
                return
        except Exception:
            pass
        time.sleep(0.25)
    raise RuntimeError(f"OmniCarto Studio failed to start at {url} within {timeout_sec}s")


@pytest.fixture(scope="module")
def studio_server():
    """Start single-port production OmniCarto Studio in --mock mode on port 8080."""
    tmp_dir = Path(tempfile.mkdtemp(prefix="oc_studio_e2e_"))
    cfg_dir = tmp_dir / "configs"
    cfg_dir.mkdir(parents=True, exist_ok=True)
    # Copy a valid config into temp dir so save/invalid-edit tests never dirty repo configs
    src_cfg = REPO_ROOT / "config" / "datasets" / "ntu_viral.yaml"
    editable_cfg = cfg_dir / "e2e_editable.yaml"
    shutil.copy2(src_cfg, editable_cfg)

    data_roots = os.pathsep.join(
        [
            str(tmp_dir),
            str(REPO_ROOT / "config"),
            str(REPO_ROOT / "dataset"),
        ]
    )
    env = dict(os.environ)
    env["OMNICARTO_DATA_ROOTS"] = data_roots
    env["PYTHONPATH"] = str(REPO_ROOT / "omnicarto_web" / "backend")

    # Configure backend to discover our temp config + dataset maps
    cmd = [
        sys.executable,
        "-c",
        (
            "import uvicorn; from pathlib import Path; "
            "from app.config import StudioSettings; from app.main import create_app; "
            f"s = StudioSettings("
            f"data_roots=[Path({str(tmp_dir)!r}), Path({str(REPO_ROOT / 'config')!r}), Path({str(REPO_ROOT / 'dataset')!r})], "
            f"config_roots=[Path({str(cfg_dir)!r}), Path({str(REPO_ROOT / 'config')!r})], "
            f"map_roots=[Path({str(REPO_ROOT / 'dataset')!r}), Path({str(tmp_dir)!r})], "
            f"mode_override='MOCK'); "
            f"uvicorn.run(create_app(s), host='127.0.0.1', port={STUDIO_PORT}, log_level='warning')"
        ),
    ]
    proc = subprocess.Popen(
        cmd,
        cwd=str(REPO_ROOT),
        env=env,
        start_new_session=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    try:
        _wait_server_ready(BASE_URL, timeout_sec=15.0)
        yield {"url": BASE_URL, "tmp_dir": tmp_dir, "editable_cfg": editable_cfg}
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=5.0)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        shutil.rmtree(tmp_dir, ignore_errors=True)


@pytest.fixture(scope="module")
def browser():
    with sync_playwright() as pw:
        launch_kwargs = {
            "headless": True,
            "args": [
                "--no-sandbox",
                "--disable-dev-shm-usage",
                "--use-gl=angle",
                "--use-angle=swiftshader",
                "--enable-webgl",
                "--ignore-gpu-blocklist",
                "--enable-precise-memory-info",
            ],
        }
        if CHROME_BIN:
            launch_kwargs["executable_path"] = CHROME_BIN
        br: Browser = pw.chromium.launch(**launch_kwargs)
        yield br
        br.close()


def _attach_error_collectors(page: Page) -> tuple[List[str], List[str]]:
    console_errors: List[str] = []
    page_errors: List[str] = []
    page.on(
        "console",
        lambda msg: console_errors.append(msg.text) if msg.type == "error" else None,
    )
    page.on("pageerror", lambda exc: page_errors.append(str(exc)))
    return console_errors, page_errors


def test_full_e2e_regression_and_screenshots(studio_server, browser: Browser) -> None:
    """Full UI regression across all 4 workspaces + 1440x900 HD screenshots."""
    SCREENSHOT_DIR.mkdir(parents=True, exist_ok=True)
    ctx = browser.new_context(viewport={"width": 1440, "height": 900})
    page = ctx.new_page()
    console_errors, page_errors = _attach_error_collectors(page)

    try:
        # 1. Open Live Ops & verify WebGL canvas + binary point cloud stream
        page.goto(studio_server["url"], wait_until="networkidle")
        page.wait_for_selector("text=MOCK SIM", timeout=10_000)
        page.wait_for_selector("text=WS Live", timeout=10_000)
        page.wait_for_selector("canvas", timeout=10_000)

        # Wait until Three.js engine has received both Global Map and Current Scan binary frames
        page.wait_for_function(
            "() => window.__OMNICARTO_DEBUG__ && "
            "window.__OMNICARTO_DEBUG__.getStats().scanPoints > 0 && "
            "window.__OMNICARTO_DEBUG__.getStats().globalMapPoints > 0",
            timeout=10_000,
        )
        time.sleep(0.8)  # Let trajectory accumulate a clean curve for screenshot
        stats = page.evaluate("() => window.__OMNICARTO_DEBUG__.getStats()")
        assert stats["renderedPoints"] > 0
        assert stats["scanPoints"] >= 2000
        assert stats["contextLostCount"] == 0

        # Screenshot 1: Live Ops
        page.screenshot(path=str(SCREENSHOT_DIR / "live_ops.png"))

        # 2. Lifecycle state machine transitions via UI buttons:
        #    active -> Deactivate -> Cleanup (confirm modal) -> Configure -> Activate
        node_badge = page.locator("header strong").first

        page.get_by_role("button", name="Deactivate", exact=True).click()
        page.wait_for_function(
            "() => document.querySelector('header strong')?.textContent?.trim() === 'inactive'",
            timeout=5_000,
        )

        page.get_by_role("button", name="Cleanup", exact=True).click()
        page.get_by_role("button", name="确认 Cleanup", exact=True).click()
        page.wait_for_function(
            "() => document.querySelector('header strong')?.textContent?.trim() === 'unconfigured'",
            timeout=5_000,
        )

        page.get_by_role("button", name="Configure", exact=True).click()
        page.wait_for_function(
            "() => document.querySelector('header strong')?.textContent?.trim() === 'inactive'",
            timeout=5_000,
        )

        page.get_by_role("button", name="Activate", exact=True).click()
        page.wait_for_function(
            "() => document.querySelector('header strong')?.textContent?.trim() === 'active'",
            timeout=5_000,
        )
        assert node_badge.inner_text().strip().lower() == "active"

        # 3. Toggle Current Scan color mode & camera views
        page.get_by_role("button", name="图层与着色").click()
        page.get_by_role("button", name="青绿高亮").click()
        page.get_by_role("button", name="按 sensor_id 分色").click()
        page.get_by_role("button", name="图层与着色").click()  # close popover

        page.get_by_role("button", name="Follow Car").click()
        page.get_by_role("button", name="Top-Down 2D").click()
        page.get_by_role("button", name="Free Orbit").click()

        # 4. 3D Canvas click-and-drag manual relocalization -> assert POST 200
        page.get_by_role("button", name="点选重定位").click()
        canvas = page.locator("canvas").first
        box = canvas.bounding_box()
        assert box is not None
        cx = box["x"] + box["width"] * 0.5
        cy = box["y"] + box["height"] * 0.5
        page.mouse.move(cx, cy)
        page.mouse.down()
        page.mouse.move(cx + 80, cy - 40, steps=6)
        page.mouse.up()

        page.wait_for_selector("text=下发手动重定位先验", timeout=5_000)
        with page.expect_response(
            lambda r: "/api/ros/trigger_relocalization" in r.url and r.request.method == "POST"
        ) as resp_info:
            page.get_by_role("button", name="确认重定位").click()
        assert resp_info.value.status == 200

        # 5. Switch to Offline Workbench & capture screenshot
        page.locator("nav button").nth(1).click()
        page.wait_for_selector("text=Offline Workbench", timeout=5_000)
        time.sleep(0.4)
        page.screenshot(path=str(SCREENSHOT_DIR / "offline_workbench.png"))

        # 6. Switch to Map Studio & capture screenshot
        page.locator("nav button").nth(2).click()
        page.wait_for_selector("text=.omap 地图库", timeout=5_000)
        time.sleep(1.5)  # Allow SoA binary map preview to load if .omap exists
        page.screenshot(path=str(SCREENSHOT_DIR / "map_studio.png"))

        # 7. Switch to Config & Calib, capture screenshot, then test invalid quat rejection & valid save
        page.locator("nav button").nth(3).click()
        page.wait_for_selector("text=多雷达 6-DoF 外参微调", timeout=5_000)
        time.sleep(0.8)
        page.screenshot(path=str(SCREENSHOT_DIR / "config_calib.png"))

        # Select our temp editable config file
        cfg_select = page.locator("select").first
        cfg_select.select_option(str(studio_server["editable_cfg"]))
        page.wait_for_selector("text=C++ 校验通过", timeout=6_000)

        # Switch to Advanced YAML editor and inject illegal non-unit quaternion (w: 2.5)
        page.get_by_role("button", name="高级 YAML 源码").click()
        ta = page.locator("textarea").first
        orig_yaml = ta.input_value()
        bad_yaml = orig_yaml.replace("rotation: {w: 1.0,", "rotation: {w: 2.5,", 1)
        ta.fill(bad_yaml)

        # Assert C++ validation error highlighted & Save button disabled!
        page.wait_for_selector("text=校验失败", timeout=6_000)
        page.wait_for_selector("text=sensors.lidars[0].extrinsic.rotation", timeout=5_000)
        save_btn = page.get_by_role("button", name="原子保存")
        assert save_btn.is_disabled(), "Save button MUST be disabled when C++ validation fails!"

        # Fix quaternion back to valid unit norm & save atomically
        fixed_yaml = orig_yaml.replace("rate_hz: 388.5", "rate_hz: 400.0")
        ta.fill(fixed_yaml)
        page.wait_for_selector("text=C++ 校验通过", timeout=6_000)
        assert not save_btn.is_disabled()

        with page.expect_response(
            lambda r: "/api/configs/save" in r.url and r.request.method == "POST"
        ) as save_resp:
            save_btn.click()
        assert save_resp.value.status == 200
        assert Path(f"{studio_server['editable_cfg']}.bak").is_file()

        assert console_errors == [], f"Console errors detected: {console_errors}"
        assert page_errors == [], f"Uncaught page errors detected: {page_errors}"
    finally:
        ctx.close()


def test_webgl_60s_streaming_and_tab_switch_stress(studio_server, browser: Browser) -> None:
    """60-second 10 Hz streaming stress test with 10 full 4-workspace tab switches."""
    # Ensure mock server is in active state even if run standalone or after a failed test
    st = httpx.get(f"{studio_server['url']}/api/system/status", timeout=3.0).json()
    if st["lifecycle_state"] == "unconfigured":
        httpx.post(f"{studio_server['url']}/api/ros/lifecycle/configure", timeout=3.0)
        httpx.post(f"{studio_server['url']}/api/ros/lifecycle/activate", timeout=3.0)
    elif st["lifecycle_state"] == "inactive":
        httpx.post(f"{studio_server['url']}/api/ros/lifecycle/activate", timeout=3.0)

    ctx = browser.new_context(viewport={"width": 1440, "height": 900})
    page = ctx.new_page()
    console_errors, page_errors = _attach_error_collectors(page)

    try:
        page.goto(studio_server["url"], wait_until="networkidle")
        page.wait_for_function(
            "() => window.__OMNICARTO_DEBUG__ && window.__OMNICARTO_DEBUG__.getStats().scanPoints > 0",
            timeout=10_000,
        )

        def sample_metrics(label: str) -> Dict[str, float]:
            m = page.evaluate(
                "() => {"
                "  const s = window.__OMNICARTO_DEBUG__.getStats();"
                "  const heapMb = (performance && performance.memory) ? performance.memory.usedJSHeapSize / 1048576 : -1;"
                "  return { ...s, heapMb };"
                "}"
            )
            print(
                f"[WebGL Stress {label}] geometries={m['geometries']} textures={m['textures']} "
                f"points={m['renderedPoints']} contextLost={m['contextLostCount']} "
                f"fps={m['fps']:.1f} heap={m['heapMb']:.2f}MB",
                flush=True,
            )
            return m

        t_start = time.monotonic()
        baseline = sample_metrics("t=0s")
        samples = [baseline]

        # 10 full tab-switch cycles spread across 60 seconds (~6s per cycle)
        for cycle in range(1, 11):
            for tab_idx in (1, 2, 3, 0):
                page.locator("nav button").nth(tab_idx).click()
                time.sleep(0.35)
            # Remain on Live Ops streaming for the remainder of this 6-second slice
            target_t = t_start + cycle * 6.0
            remain = target_t - time.monotonic()
            if remain > 0:
                time.sleep(remain)
            if cycle in (3, 6, 10):
                samples.append(sample_metrics(f"cycle={cycle} t={time.monotonic()-t_start:.1f}s"))

        final = samples[-1]
        total_elapsed = time.monotonic() - t_start
        assert total_elapsed >= 58.0

        # Assertions: zero WebGL context loss, flat geometry count, bounded heap, live points, 0 errors
        assert final["contextLostCount"] == 0, "WebGL context was lost during 60s stress test!"
        assert abs(final["geometries"] - baseline["geometries"]) <= 2, (
            f"WebGL geometry leak detected: {baseline['geometries']} -> {final['geometries']}"
        )
        assert final["renderedPoints"] > 0 and final["scanPoints"] > 0
        if baseline["heapMb"] > 0 and final["heapMb"] > 0:
            heap_growth = final["heapMb"] - baseline["heapMb"]
            assert heap_growth < 60.0, f"JS heap grew excessively: +{heap_growth:.2f} MB"

        # Verify UI still responds crisply after 60s stress
        page.get_by_role("button", name="Reset").click()
        assert console_errors == [], f"Console errors during 60s stress: {console_errors}"
        assert page_errors == [], f"Page errors during 60s stress: {page_errors}"
    finally:
        ctx.close()
