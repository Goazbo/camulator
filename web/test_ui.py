#!/usr/bin/env python3
"""Clicks through the web UI in headless Chrome. Standard library only.

    web/test_ui.py [SHOTS] [--only NAME]

Needs target/release/camulator (cargo build --release -p camulator-cli) and
Google Chrome. Starts its own server and browser with temporary directories.
Screenshots go to the directory SHOTS, if given. It runs in steps that do not
depend on each other; --only runs one of them.

Here are first the browser, then helpers that look at the page, then what the
steps check, and last the steps themselves (STEPS) with main.
"""
import argparse
import base64
import fcntl
import json
import os
import re
import select
import shutil
import subprocess
import tempfile
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "crates/camulator/tests/data"
SHOTS = None  # directory for screenshots, from the command line
CHROME = shutil.which("google-chrome") or shutil.which("chromium")


class Browser:
    """One page, driven over the DevTools pipe."""

    def __init__(self, profile):
        # Chrome reads the commands from its descriptor 3 and answers on 4.
        to_read, to_write = os.pipe()
        from_read, from_write = os.pipe()
        # Out of the way of 3 and 4, which Chrome uses.
        child = [fcntl.fcntl(fd, fcntl.F_DUPFD, 10) for fd in (to_read, from_write)]
        os.close(to_read)
        os.close(from_write)

        def plumb():
            os.dup2(child[0], 3)
            os.dup2(child[1], 4)

        self.process = subprocess.Popen(
            [CHROME, "--headless=new", "--remote-debugging-pipe", f"--user-data-dir={profile}",
             "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--no-first-run",
             "--disable-background-networking", "--window-size=1400,900", "about:blank"],
            preexec_fn=plumb, close_fds=False, stderr=subprocess.DEVNULL)
        for descriptor in child:
            os.close(descriptor)

        # The pipe's ends here, what has come in, and what the page did wrong or asked for.
        self.out, self.inp = to_write, from_read
        self.buffer, self.number, self.session = b"", 0, None
        self.errors, self.requests = [], []
        self.loads = 0  # how often a page has finished loading

        # A page of its own, which tells of all that the tests look at.
        target = self.call("Target.createTarget", url="about:blank")["targetId"]
        self.session = self.call("Target.attachToTarget", targetId=target, flatten=True)["sessionId"]
        for domain in ("Page", "Runtime", "Log", "Network"):
            self.call(f"{domain}.enable")

    def send(self, method, **params):
        """Sends a DevTools command without waiting. Returns its number."""
        self.number += 1
        message = {"id": self.number, "method": method, "params": params}
        if self.session:
            message["sessionId"] = self.session
        unsent = json.dumps(message).encode() + b"\0"
        while unsent:
            unsent = unsent[os.write(self.out, unsent):]
        return self.number

    def read(self, timeout):
        """The next message, or None."""
        while b"\0" not in self.buffer:
            if not select.select([self.inp], [], [], timeout)[0]:
                return None
            chunk = os.read(self.inp, 1 << 20)
            if not chunk:
                raise RuntimeError("Chrome is gone")
            self.buffer += chunk
        raw, self.buffer = self.buffer.split(b"\0", 1)
        message = json.loads(raw)
        self.event(message.get("method"), message.get("params", {}))
        return message

    def event(self, method, p):
        """Collects the errors, the requests and the loads of the page."""
        if method == "Page.loadEventFired":
            self.loads += 1
        elif method == "Runtime.exceptionThrown":
            self.errors.append(p["exceptionDetails"]["exception"]["description"])
        elif method == "Runtime.consoleAPICalled" and p["type"] in ("error", "warning"):
            self.errors.append(" ".join(str(a.get("value", a.get("description"))) for a in p["args"]))
        elif method == "Log.entryAdded" and p["entry"]["level"] == "error":
            self.errors.append(f"{p['entry']['text']} {p['entry'].get('url', '')}")
        elif method == "Network.requestWillBeSent":
            self.requests.append((p["request"]["method"], p["request"]["url"]))

    def call(self, method, **params):
        """A DevTools command, and its result."""
        number = self.send(method, **params)
        while True:
            message = self.read(60)
            if message is None:
                raise RuntimeError(f"no answer to {method}")
            if message.get("id") == number:
                if "error" in message:
                    raise RuntimeError(f"{method}: {message['error']}")
                return message["result"]

    def sleep(self, seconds):
        """Waits while taking in what the page does."""
        end = time.time() + seconds
        while time.time() < end:
            self.read(max(0, end - time.time()))

    def js(self, expression):
        """Runs JavaScript in the page and returns its value, of a promise when it is there."""
        reply = self.call("Runtime.evaluate", expression=expression, awaitPromise=True,
                          returnByValue=True)
        if "exceptionDetails" in reply:
            raise RuntimeError(f"{expression}: {reply['exceptionDetails']['exception']['description']}")
        return reply["result"].get("value")

    def wait(self, expression, seconds=60):
        """Until the JavaScript expression is true."""
        end = time.time() + seconds
        while time.time() < end:
            if self.js(f"!!({expression})"):
                return
            self.sleep(0.1)
        self.shot("failure")
        page = self.js('document.body.innerText')[:2000]
        raise AssertionError(f"never true: {expression}\n{page}\n{self.errors}")

    def reload(self):
        """Loads the page anew, and waits until it is there: the old one would
        else be asked."""
        loads = self.loads
        self.call("Page.reload")
        until(self, lambda: self.loads > loads, seconds=60)

    def frames(self):
        """Until the page has drawn what it was told to: what waits for one
        frame has run before the next."""
        self.js("new Promise((done) => requestAnimationFrame(() => requestAnimationFrame(done)))")

    def resize(self, wide, high):
        """The window in this size, laid out."""
        self.call("Emulation.setDeviceMetricsOverride", width=wide, height=high, deviceScaleFactor=1,
                  mobile=False)
        self.wait(f"innerWidth === {wide} && innerHeight === {high}")
        self.frames()

    def scheme(self, name):
        """The page in the "light" or "dark" scheme, drawn."""
        self.call("Emulation.setEmulatedMedia", features=[{"name": "prefers-color-scheme", "value": name}])
        self.wait(f"matchMedia('(prefers-color-scheme: {name})').matches")
        self.frames()

    def click(self, selector):
        """A real click in the middle of the element, once it stays in place."""
        at = None
        while True:
            # Scrolled into sight, then asked for its place until that no longer changes.
            before, at = at, self.js(f"""(() => {{ const e = document.querySelector({json.dumps(selector)});
                e.scrollIntoView({{block: "nearest"}}); const r = e.getBoundingClientRect();
                return [r.x + r.width / 2, r.y + r.height / 2]; }})()""")
            if at == before:
                break
            time.sleep(0.1)
        x, y = at
        for kind in ("mousePressed", "mouseReleased"):
            self.call("Input.dispatchMouseEvent", type=kind, x=x, y=y, button="left", clickCount=1)

    def key(self, key, code, modifiers=0):
        """Presses a key: its name and its Windows code; 8 as modifiers is Shift."""
        for kind in ("keyDown", "keyUp"):
            self.call("Input.dispatchKeyEvent", type=kind, key=key, windowsVirtualKeyCode=code,
                      modifiers=modifiers)

    def tab(self, back=False):
        """The Tab key, or with `back` Shift+Tab. Returns what has the focus."""
        self.key("Tab", 9, 8 if back else 0)
        return self.js("document.activeElement.id || document.activeElement.textContent.trim()")

    def enter(self, selector, entered, kind="input"):
        """Sets a field's value and tells the page with an event of this kind."""
        self.js(f"""(() => {{ const e = document.querySelector({json.dumps(selector)});
            e.value = {json.dumps(str(entered))};
            e.dispatchEvent(new Event({json.dumps(kind)}, {{bubbles: true}})); }})()""")

    def files(self, selector, file_path):
        """Chooses a file in a file input."""
        root = self.call("DOM.getDocument")["root"]["nodeId"]
        node = self.call("DOM.querySelector", nodeId=root, selector=selector)["nodeId"]
        self.call("DOM.setFileInputFiles", nodeId=node, files=[str(file_path)])

    def rect(self, selector):
        """[x, y, width, height] of the element in the window."""
        return self.js(f"""(() => {{ const r = document.querySelector({json.dumps(selector)})
            .getBoundingClientRect(); return [r.x, r.y, r.width, r.height]; }})()""")

    def mouse(self, kind, x, y):
        """A mouse event with the left button down, for drags."""
        self.call("Input.dispatchMouseEvent", type=kind, x=x, y=y, button="left", buttons=1,
                  clickCount=1)

    def shot(self, name, selector=None):
        """A screenshot into SHOTS, of the window or larger of one element."""
        if SHOTS:
            SHOTS.mkdir(parents=True, exist_ok=True)
            clip = {}  # the whole window
            if selector:
                self.js(f"document.querySelector({json.dumps(selector)}).scrollIntoView()")
                x, y, width, height = self.rect(selector)
                area = {"x": x - 10, "y": y, "width": width + 20, "height": height + 6, "scale": 2}
                clip["clip"] = area
            data = self.call("Page.captureScreenshot", **clip)["data"]
            (SHOTS / f"{name}.png").write_bytes(base64.b64decode(data))


def serve(data, address="127.0.0.1:0"):
    """A server whose data directory is under `data`. Returns the process and its URL."""
    server = subprocess.Popen(
        [ROOT / "target/release/camulator", "serve", "--address", address],
        env=dict(os.environ, XDG_DATA_HOME=str(data)), stdout=subprocess.PIPE, text=True)
    line = server.stdout.readline()
    url = "http://" + line.split("http://")[-1].split()[0].rstrip("/")
    return server, url


def text(b, selector):
    return b.js(f"document.querySelector({json.dumps(selector)}).innerText")


def disabled(b, selector):
    return b.js(f"document.querySelector({json.dumps(selector)}).disabled")


def status(b, word, seconds=60):
    """Waits until the header says this."""
    b.wait(f"document.querySelector('#status').textContent === {json.dumps(word)}", seconds)


def path(name):
    """The selector of the input of this value of the job."""
    return f'[data-path="{name}"]'


def server_job(b):
    """The job as the server has it, which the page has sent."""
    return b.js("fetch('/api/job').then((r) => r.json())")


def until(b, holds, what=None, seconds=10):
    """Until `holds()` is true; `what()` tells what there is instead."""
    end = time.time() + seconds
    while not holds():
        assert time.time() < end, what() if what else "never true"
        b.sleep(0.1)


def unsent(b):
    """For what must not be sent, so that nothing can be waited for: longer than
    the 400 ms for which the page holds back an edit."""
    b.sleep(1)


def estimated(b, edit):
    """Does `edit`, and waits until the page has sent it and has the estimate."""
    b.js("performance.clearResourceTimings()")
    edit()
    b.wait("performance.getEntriesByName(location.origin + '/api/job/estimate').length")
    b.frames()


def wait_slow(b, expected):
    """Until the server's job has this slow_down, and the page is idle again."""
    slow_down = lambda: server_job(b)["optimize"]["slow_down"]
    until(b, lambda: slow_down() == expected, lambda: (slow_down(), expected))
    status(b, "Simulated")
    b.wait("!document.querySelector('#optimize').disabled")


def highest_load(b):
    """The highest load of the first tool, from the server."""
    return b.js("""fetch('/api/result/histogram').then((r) => r.json())
        .then((h) => h.tools[0].bins.at(-1).to)""")


def value(b, selector):
    return b.js(f"document.querySelector({json.dumps(selector)}).value")


def over(b):
    """How many bars of the histogram are above the load limit."""
    return b.js("document.querySelectorAll('#histogram button.over').length")


def show_tab(b, name):
    """Clicks a tab under the gcode."""
    b.click(f"#tab-{name}")
    assert selected_tab(b) == name


def selected_tab(b):
    """The one selected tab, after a check that only its panel shows."""
    state = b.js("""[...document.querySelectorAll('[role=tab]')].map((t) => [t.id.slice(4),
        t.ariaSelected, document.getElementById(t.getAttribute('aria-controls')).hidden, t.tabIndex])""")
    chosen = [name for name, selected, _, _ in state if selected == "true"]
    assert len(chosen) == 1, state
    assert all((hidden, index) == ((False, 0) if name == chosen[0] else (True, -1))
               for name, _, hidden, index in state), state
    return chosen[0]


def flag(b, name):
    """The mark of a tab: "bad", "warn" or ""."""
    return b.js(f"document.querySelector('#tab-{name} b').className")


def seen(b, selector):
    """Whether the element is there and has a size."""
    return b.js(f"!!document.querySelector({json.dumps(selector)})?.getClientRects().length")


def open_tips(b):
    """The texts of the explanations that show."""
    return b.js("[...document.querySelectorAll('.tip:not([hidden])')].map((e) => e.textContent)")


def sections(b):
    """The left panel: all of it always there, under headers."""
    assert b.js("[...document.querySelectorAll('#setup h2')].map((e) => e.textContent)") == \
        ["Program", "Stock", "Machine", "Tools", "Optimize", "Advanced"]
    assert not b.js("!!document.querySelector('#setup details, #setup summary')")
    for name in ("optimize.lead_in", "analysis.workers", "start.2"):
        assert seen(b, path(name)), name


def tooltips(b):
    """The explanations open and close by keyboard, mouse and Escape. Warnings are
    never in them."""
    voxel = path("voxel")
    assert not open_tips(b)
    # A click into a field shows nothing.
    b.click(voxel)
    assert not open_tips(b)
    # The keyboard does, beside the panel: it covers no field.
    b.js(f"document.querySelector('{path('stock.xy_zero.1')}').focus()")
    b.tab()
    assert b.js("document.activeElement.dataset.path") == "voxel"
    tips = open_tips(b)
    assert len(tips) == 1 and "half the depth of cut" in tips[0], tips
    described = b.js(f"""document.getElementById(document.querySelector('{voxel}')
        .getAttribute('aria-describedby')).textContent""")
    assert described == tips[0]
    tip, panel = b.rect(".tip:not([hidden])"), b.rect("#setup")
    assert tip[0] >= panel[0] + panel[2] and tip[0] + tip[2] <= b.js("innerWidth"), (tip, panel)
    assert tip[1] >= 0 and tip[1] + tip[3] <= b.js("innerHeight"), tip
    b.shot("tooltip")
    b.key("Escape", 27)
    assert not open_tips(b)
    # Leaving the field closes it.
    b.tab(back=True)
    assert "Y0" in open_tips(b)[0]
    b.tab(back=True)
    assert "X0" in open_tips(b)[0]
    b.js("document.activeElement.blur()")
    assert not open_tips(b)
    # The "?" by mouse, until a click elsewhere or Escape.
    question_mark = ".field:has([data-path='voxel']) .help"
    b.click(question_mark)
    # Nothing to wait for: it must still be there when the 200 ms are over after
    # which a tip that the mouse only passed over goes.
    b.sleep(0.4)
    assert len(open_tips(b)) == 1
    b.click("h1")
    assert not open_tips(b)
    b.click(question_mark)
    b.key("Escape", 27)
    assert not open_tips(b)
    # Hover, and it goes again.
    x, y, width, height = b.rect(question_mark)
    b.call("Input.dispatchMouseEvent", type="mouseMoved", x=700, y=450)
    b.call("Input.dispatchMouseEvent", type="mouseMoved", x=x + width / 2, y=y + height / 2)
    b.wait("document.querySelector('.tip:not([hidden])')", 2)
    b.call("Input.dispatchMouseEvent", type="mouseMoved", x=700, y=450)
    b.wait("!document.querySelector('.tip:not([hidden])')", 2)
    # Explanations are in them, warnings and errors are not.
    assert not b.js("!!document.querySelector('.tip .warn, .tip .bad, .tip.warn, .tip.bad')")
    for name in ("#coarse", "#missing", "#jobError", "#machineMark", "#serious"):
        assert b.js(f"!document.querySelector('{name}').closest('.tip')"), name


# The names of what Tab should reach in the left panel, in the order seen.
ON_SCREEN = """[...document.querySelectorAll('#setup :is(input, select, button, a[href], [tabindex])')]
    .filter((e) => e.tabIndex >= 0 && !e.disabled && e.getClientRects().length)
    .map((e) => ({name: e.id || e.textContent.trim(), at: e.getBoundingClientRect()}))
    .sort((a, b) => a.at.top - b.at.top || a.at.left - b.at.left).map((e) => e.name)"""


def tabbing(b):
    """Tab goes through the left side in the order seen, also backwards, and
    keeps its place when a change redraws the panel. Wants two tools."""
    order = b.js(ON_SCREEN)
    assert {"file", "shape", "machine", "rotaryY", "tool1", "tool2", "editTools", "leadIn",
            "workers", "startAngle"} <= set(order), order
    assert b.js("[...document.querySelectorAll('[tabindex]')].every((e) => e.tabIndex <= 0)")
    b.js("document.querySelector('#file').focus()")
    b.tab(back=True)
    assert b.js("!document.activeElement.closest('#setup')"), "no way out at the top"
    walk = [b.tab()]
    while len(walk) < len(order):
        walk.append(b.tab())
        # In sight, with a ring, and no tooltip over it or the next field.
        ok = b.js("""(() => { const e = document.activeElement, at = e.getBoundingClientRect(),
            panel = document.querySelector('#setup').getBoundingClientRect(),
            tip = document.querySelector('.tip:not([hidden])')?.getBoundingClientRect();
            return at.top >= panel.top && at.bottom <= panel.bottom
                && getComputedStyle(e).outlineStyle !== 'none' && (!tip || tip.left >= panel.right); })()""")
        assert ok, walk[-1]
    assert walk == order, (walk, order)
    b.tab()
    assert b.js("!document.activeElement.closest('#setup')"), "no way out at the bottom"
    b.tab(back=True)
    back = [order[-1]] + [b.tab(back=True) for _ in order[1:]]
    assert back == order[::-1], (back, order)

    # A number is selected by Tab; typing replaces it, and Tab goes on.
    b.js("document.querySelector('#zeroY').focus()")
    assert b.tab() == "voxel"
    old = value(b, "#voxel")
    following = order[order.index("voxel") + 1]

    def type_voxel():
        b.call("Input.insertText", text="0.3")
        assert value(b, "#voxel") == "0.3", "the content was not selected"
        assert b.tab() == following

    estimated(b, type_voxel)
    assert b.js("document.activeElement.id") == following
    b.enter("#voxel", old)

    # The rows of the tools are made again after a change of a tool.
    b.js("document.querySelector('#tool1').focus()")
    old_tool = value(b, "#tool1")
    def change_tool():
        b.enter("#tool1", "1", "change")
        assert b.js("document.activeElement.id") == "tool1"

    estimated(b, change_tool)
    assert b.js("document.activeElement.id") == "tool1"
    assert b.tab() == "tool2"
    b.enter("#tool1", old_tool, "change")
    # And after a change of the machine.
    b.js("document.querySelector('#machine').focus()")
    old_machine = value(b, "#machine")
    other = b.js("""[...document.querySelector('#machine').options]
        .find(o => o.text.includes('Tormach')).value""")
    estimated(b, lambda: b.enter("#machine", other, "change"))
    assert b.js("document.activeElement.id") == "machine"
    assert b.tab() == b.js(ON_SCREEN)[b.js(ON_SCREEN).index("machine") + 1]
    b.enter("#machine", old_machine, "change")


def bar_height(b):
    """The bar above the picture keeps its height, so that the picture stays."""
    for wide, high in ((1400, 900), (1920, 1080), (1000, 700), (900, 700)):
        b.resize(wide, high)
        places = lambda: (b.rect("#center .bar")[3], b.rect("#canvasBox"))
        first = places()

        # No row of the bar is empty while the percentiles are not shown.
        under = b.js("""(() => { const bar = document.querySelector('#center .bar');
            const lowest = Math.max(...[...bar.querySelectorAll('button, input')]
                .filter((e) => getComputedStyle(e).visibility === 'visible')
                .map((e) => e.getBoundingClientRect().bottom));
            return bar.getBoundingClientRect().bottom - lowest; })()""")
        assert under < 16, (wide, under)

        # Nothing moves when the paths and their percentiles come and go.
        for control in ("#paths", "#percentiles button:nth-child(2)", "#percentiles button:first-child",
                        "#colorLoad", "#colorLoad", "#paths"):
            b.click(control)
            b.frames()
            assert places() == first, (wide, control, places(), first)
        assert b.js("document.documentElement.scrollWidth") <= wide

        b.click("#paths")
        b.click("#percentiles button:nth-child(4)")
        b.wait("document.querySelector('#pathLoads').textContent")
        b.frames()
        b.shot(f"size_{wide}")
        b.click("#percentiles button:first-child")
        b.click("#paths")
    # A window too narrow for the three columns scrolls; nothing covers anything.
    b.resize(600, 700)
    scrolled = b.js("document.documentElement.scrollWidth")
    assert scrolled == 800, scrolled
    left, center, side = (b.rect(s) for s in ("#setup", "#center", "#side"))
    assert left[0] + left[2] <= center[0] and center[0] + center[2] <= side[0], (left, center, side)
    for selector in ("#center .bar", "#canvasBox"):
        element = f"document.querySelector('{selector}')"
        assert b.js(f"{element}.scrollWidth <= {element}.clientWidth"), selector
    assert b.js("document.documentElement.scrollHeight <= document.documentElement.clientHeight")
    b.shot("size_600")
    b.call("Emulation.clearDeviceMetricsOverride")


def one_tab_stop(b):
    """The bars of the histogram are one stop of the Tab key, and the arrows move
    among them."""
    stops = lambda: b.js("[...document.querySelectorAll('#histogram button')].map((e) => e.tabIndex)")
    at = lambda: b.js("[...document.querySelectorAll('#histogram button')].indexOf(document.activeElement)")
    count = len(stops())
    assert count == 50 and stops() == [0] + [-1] * 49, stops()
    b.js("document.querySelector('#histogram button').focus()")
    # A key, its code, and the bar it leads to.
    for key, code, bar in (("ArrowRight", 39, 1), ("ArrowRight", 39, 2), ("ArrowLeft", 37, 1),
                           ("End", 35, 49), ("ArrowRight", 39, 0), ("ArrowLeft", 37, 49),
                           ("Home", 36, 0), ("End", 35, 49)):
        b.key(key, code)
        assert at() == bar and stops() == [0 if i == bar else -1 for i in range(count)], (key, at(), stops())
    # The bar moved to is the chosen one.
    title = b.js("document.activeElement.title")
    b.wait(f"document.querySelector('#histLines p')?.textContent.startsWith({json.dumps(title)})")
    b.tab()
    assert at() == -1, "Tab stayed in the histogram"
    b.tab(back=True)
    assert at() == 49


def explained_times(b):
    """Contact and Air have a "?" that the Tab key reaches."""
    for name, words in (("Contact", "air margin"), ("Air", "nothing")):
        question_mark = f"""document.querySelector('#summary [aria-label="About {name}"]')"""
        assert b.js(f"{question_mark}.tabIndex") == 0
        # From the panel, by keyboard.
        b.js("document.querySelector('#panel-simulation').focus()")
        b.key("Shift", 16)
        while b.js(f"document.activeElement !== {question_mark}"):
            assert b.tab(), "not reached"
        tips = open_tips(b)
        assert len(tips) == 1 and words in tips[0], tips
        b.key("Escape", 27)
        assert not open_tips(b)


def keyboard_tabs(b):
    """The arrows, Home and End move among the tabs. Starts on the simulation tab."""
    assert selected_tab(b) == "simulation"
    b.js("document.querySelector('#tab-simulation').focus()")
    for key, code, name in (("ArrowRight", 39, "load"), ("ArrowRight", 39, "optimization"),
                            ("ArrowRight", 39, "simulation"), ("ArrowLeft", 37, "optimization"),
                            ("Home", 36, "simulation"), ("End", 35, "optimization"),
                            ("Home", 36, "simulation")):
        b.key(key, code)
        assert selected_tab(b) == name and b.js("document.activeElement.id") == f"tab-{name}", (key, name)


def serious(b):
    """A G0 that cuts and a warning are seen whatever tab is open. The server is
    given neither, so the page is told."""
    b.js("""(() => { const real = window.fetch; window.fetch = async (url, options) => {
        const answer = await real(url, options);
        if (url !== "/api/result") return answer;
        const body = await answer.json();
        body.rapid_cuts = [4];
        body.warnings = [{line: 5, message: "test warning"}];
        return new Response(JSON.stringify(body)); }; })()""")

    b.click("#simulate")
    status(b, "Simulated")
    b.wait("document.querySelector('#serious button')")
    assert selected_tab(b) == "simulation"
    assert flag(b, "simulation") == "bad" and flag(b, "optimization") == ""
    assert "test warning" in text(b, "#summary") and "line 5" in text(b, "#summary")
    for name in ("load", "optimization"):
        show_tab(b, name)
        assert seen(b, "#serious button") and "G0 cuts material" in text(b, "#serious")
        assert "Chuck, clamps and soft jaws are not checked." in text(b, "#alerts")
    assert b.js("document.querySelector('#tab-simulation').ariaLabel") == "Simulation, has a failure"
    b.shot("serious")
    b.click("#serious button")
    assert selected_tab(b) == "simulation"


# A line of gcode, and how it is colored: class:text of each part.
TOKENS = [
    ("N10 G1 X1.5 Y-2 Z.5 A90 F600 (cut X1)",
     "n:N10 g:G1 x:X1.5 y:Y-2 z:Z.5 a:A90 fs:F600 c:(cut X1)"),
    ("G2 X1 I0.5 J0 K0 R2 ; arc (of Y2)", "g:G2 x:X1 ijk:I0.5 ijk:J0 ijk:K0 ijk:R2 c:; arc (of Y2)"),
    ("M3 S10000", "m:M3 fs:S10000"),
    ("T1 M6", "t:T1 m:M6"),
    ("  g0x 1y+2", "g:g0 x:x 1 y:y+2"),
    ("(<b>not markup</b>)", "c:(<b>not markup</b>)"),
    ("%", ""),
]


def tokens(b, work):
    """The colors of the gcode. A row's text stays exactly its line."""
    gcode_file = work / "tokens.nc"
    gcode_file.write_text("\n".join(line for line, _ in TOKENS) + "\n")
    b.files("#file", gcode_file)
    b.wait("document.querySelector('#fileInfo').textContent.includes('tokens.nc')")
    for i, (line, expected) in enumerate(TOKENS):
        got, spans = b.js(f"""(() => {{ const s = document.querySelector('#line{i} > span');
            const parts = [...s.children].map((e) => e.className + ':' + e.textContent.trimEnd());
            return [s.textContent, parts.join(' ')]; }})()""")
        assert got == line and spans == expected, (line, got, spans)
    colors = b.js("""['x', 'y', 'z', 'a']
        .map((c) => getComputedStyle(document.querySelector('#gcode .' + c)).color)""")
    assert len(set(colors)) == 4, colors
    assert not b.js("!!document.querySelector('#gcode span b')")
    b.shot("tokens", "#gcode")


def slow_down(b):
    """The load limit under the histogram. Starts and ends optimized."""
    show_tab(b, "load")
    assert disabled(b, "#slowLimit") and disabled(b, "#slowFeed")
    assert b.js("document.querySelector('#slowRange').hidden && document.querySelector('#limitLine').hidden")
    assert server_job(b)["optimize"]["slow_down"] is None and over(b) == 0
    highest = highest_load(b)
    b.requests.clear()

    # On: half the highest load. The simulation and what shows it stay.
    b.click("#slowOn")
    half = float(f"{highest / 2:.2g}")
    wait_slow(b, {"max_load": {"1": half}, "min_feed": 50})
    assert float(value(b, "#slowLimit")) == half and value(b, "#slowFeed") == "50"
    assert over(b) > 0 and "min longer" in text(b, "#slowExpect")
    assert "all tools" not in text(b, "#slowExpect")
    assert b.js("!!document.querySelector('#summary table') && !document.querySelector('#report table')")
    assert disabled(b, "#save")

    # The keyboard, on the range under the bars.
    b.js("document.querySelector('#slowRange').focus()")
    step = float(b.js("document.querySelector('#slowRange').step"))
    before = float(value(b, "#slowRange"))
    b.key("ArrowRight", 39)
    after = float(value(b, "#slowLimit"))
    assert 0 < after - before <= 1.5 * step, (before, after, step)
    wait_slow(b, {"max_load": {"1": after}, "min_feed": 50})
    assert b.js("document.activeElement.id") == "slowRange", "the range lost the focus"

    # A drag, with a pause in which the job is sent.
    b.js("document.querySelector('#slowRange').scrollIntoView({block: 'center'})")
    b.frames()
    x, y, width, height = b.rect("#histogram")
    at = b.rect("#slowRange")[1] + b.rect("#slowRange")[3] / 2
    b.mouse("mousePressed", x + width * 0.25, at)
    b.mouse("mouseMoved", x + width * 0.4, at)
    sent = lambda: server_job(b)["optimize"]["slow_down"]["max_load"]["1"]
    until(b, lambda: abs(sent() / highest - 0.4) < 0.02, sent)
    b.mouse("mouseMoved", x + width * 0.75, at)
    b.mouse("mouseReleased", x + width * 0.75, at)
    limit = float(value(b, "#slowLimit"))
    assert abs(limit / highest - 0.75) < 0.02, (limit, highest)
    line = b.rect("#limitLine")
    assert abs(line[0] + 1 - (x + width * limit / highest)) < 1.5, (line, x, width)
    wait_slow(b, {"max_load": {"1": limit}, "min_feed": 50})
    assert b.js("document.activeElement.id") == "slowRange"

    # The number inputs. A bad value blocks Optimize and is not sent.
    b.enter("#slowLimit", 100)
    b.enter("#slowFeed", 80)
    wait_slow(b, {"max_load": {"1": 100}, "min_feed": 80})
    assert float(value(b, "#slowRange")) == 100
    for selector, good in (("#slowLimit", 100), ("#slowFeed", 80)):
        for bad in ("", "0", "-5"):
            b.requests.clear()
            b.enter(selector, bad)
            assert b.js(f"document.querySelector('{selector}').classList.contains('invalid')"), bad
            assert disabled(b, "#optimize") and not disabled(b, "#simulate"), bad
            unsent(b)
            assert not any(m == "PUT" for m, _ in b.requests), bad
        b.enter(selector, good)
        b.wait("!document.querySelector('#optimize').disabled")

    # The simulation was never loaded again.
    b.requests.clear()
    b.enter("#slowLimit", 120)
    wait_slow(b, {"max_load": {"1": 120}, "min_feed": 80})
    loads = [u for _, u in b.requests if u.endswith(("/api/result", "/histogram", "/segments"))]
    assert not loads, loads

    for scheme in ("light", "dark"):
        b.scheme(scheme)
        part = float(f"{highest * 0.4:.2g}")
        b.enter("#slowLimit", part)
        wait_slow(b, {"max_load": {"1": part}, "min_feed": 80})
        b.shot(f"slow_{scheme}", "#histogramBox")
    b.call("Emulation.setEmulatedMedia", features=[])

    # Nothing sticks out to the side.
    for wide in (1280, 800):
        b.resize(wide, 800)
        scrolled = b.js("document.documentElement.scrollWidth")
        assert scrolled <= wide, (wide, scrolled)
        assert b.js("""(() => { const r = document.querySelector('#results');
            return r.scrollWidth <= r.clientWidth; })()"""), wide
        b.shot(f"slow_{wide}")
    b.call("Emulation.clearDeviceMetricsOverride")

    # A bad value is marked on the tab, whatever tab is open.
    b.enter("#slowFeed", "0")
    show_tab(b, "simulation")
    assert flag(b, "load") == "bad"
    b.enter("#slowFeed", 80)
    assert flag(b, "load") == ""
    show_tab(b, "load")
    slow_down_over_reloads(b)


def slow_down_over_reloads(b):
    """The limit and what it did are back after a reload of the page. Goes on
    from slow_down."""
    # A limit above the highest load is kept and shown, also after a reload.
    b.enter("#slowLimit", 1000000)
    wait_slow(b, {"max_load": {"1": 1000000}, "min_feed": 80})
    b.reload()
    status(b, "Simulated")
    b.wait("document.querySelector('#histogram button') && document.querySelector('#slowOn').checked")
    assert selected_tab(b) == "simulation"
    show_tab(b, "load")
    assert value(b, "#slowLimit") == "1000000" and value(b, "#slowFeed") == "80"
    assert over(b) == 0 and "No cutting is above" in text(b, "#slowExpect")
    assert b.js("document.querySelector('#limitLine').hidden")

    # The page is told that the program got longer, by how much it then says.
    b.enter("#slowLimit", 100)
    wait_slow(b, {"max_load": {"1": 100}, "min_feed": 80})
    b.js("""(() => { const real = window.fetch; window.fetch = async (url, options) => {
        const answer = await real(url, options);
        if (url !== "/api/optimized") return answer;
        const body = await answer.json();
        body.report.minutes_after = body.report.minutes_before + 1.5;
        return new Response(JSON.stringify(body)); }; })()""")
    # Locked while the run goes, like the settings.
    locked = b.js("""(async () => { document.querySelector('#optimize').click();
        await new Promise((r) => setTimeout(r));
        return ['#slowOn', '#slowRange', '#slowLimit', '#slowFeed']
            .every((s) => document.querySelector(s).matches(':disabled')); })()""")
    assert locked, "not locked during a run"
    status(b, "Optimized")
    # Line 36 is slowed, in pieces.
    b.wait("document.querySelector('#report table') && document.querySelector('main.diff')")
    b.js("document.querySelector('#gcode').scrollTop = 30 * 18")
    b.wait("document.querySelector('#line35 .old.Slowed') && document.querySelector('#line35 .new.Slowed')")
    assert selected_tab(b) == "optimization"
    assert not disabled(b, "#slowOn") and not disabled(b, "#slowLimit")
    assert text(b, "#line35 i") == "slow"
    report = " ".join(text(b, "#report").split())
    assert "Longer by 1.50 min" in report and "Saved" not in report, report
    assert "Highest load of T1 before" in report and "Highest load of T1 after" in report, report
    b.shot("slow_report")
    b.reload()
    status(b, "Optimized")
    b.wait("document.querySelector('#report table') && document.querySelector('#slowOn').checked")
    b.wait("document.querySelector('#report').textContent.includes('Highest load of T1 after')")
    assert value(b, "#slowLimit") == "100"
    # The marks of the lines come back too.
    b.wait("document.querySelector('#line8 .old.Deleted')")


    # Off again: nothing is slowed, and the report no longer speaks of loads.
    show_tab(b, "load")
    b.click("#slowOn")
    wait_slow(b, None)
    assert disabled(b, "#slowLimit") and over(b) == 0
    assert b.js("document.querySelector('#slowRange').hidden && document.querySelector('#slowExpect').hidden")
    b.click("#optimize")
    status(b, "Optimized")
    b.wait("document.querySelector('#report table')")
    assert selected_tab(b) == "optimization"
    assert "Highest load" not in text(b, "#report")


# Two slots: T1 deep and fast, T2 shallow and slow, so their loads differ a lot.
TWO_TOOLS = """G21 G90
T1 M6
G0 X-10 Y-6 Z5
G0 Z-2
G1 X50 F600
G0 Z5
G0 X-10 Y6
G0 Z-1
G1 X50 F600
G0 Z5
T2 M6
G0 X-5 Y0 Z5
G0 Z-0.5
G1 X45 F100
G0 Z5
"""


def pressed(b):
    """The labels of the pressed tool buttons."""
    return b.js("""[...document.querySelectorAll('#toolRow button[aria-pressed=true]')]
        .map((e) => e.innerText)""")


def limited(b):
    return b.js("[...document.querySelectorAll('#toolRow button.limited')].map((e) => e.innerText)")


def bar_titles(b):
    return b.js("[...document.querySelectorAll('#histogram button')].map((e) => e.title)")


def two_tools(b, work):
    """Each tool has its own histogram and limit. T1 is "Flat 6", T2 "Ball 3"."""
    gcode_file = work / "two_tools.nc"
    gcode_file.write_text(TWO_TOOLS)
    b.files("#file", gcode_file)
    b.enter("#shape", "Box", "change")
    b.enter("#zzero", "Surface", "change")
    for name, number in (("stock.shape.Box.x", 40), ("stock.shape.Box.y", 30), ("stock.shape.Box.z", 10),
                         ("stock.xy_zero.0", 0), ("stock.xy_zero.1", 0), ("start.2", 30),
                         ("voxel", 0.25), ("analysis.air_margin", 0.25)):
        b.enter(path(name), number)
    b.wait("document.querySelector('#fileInfo').textContent.includes('two_tools')")
    b.wait("document.querySelector('#tool2') !== null")
    b.enter("#tool1", "0", "change")
    b.enter("#tool2", "1", "change")
    b.wait("!document.querySelector('#simulate').disabled")
    b.click("#simulate")
    status(b, "Simulated")
    b.wait("document.querySelectorAll('#toolRow button').length === 2")
    assert selected_tab(b) == "simulation"

    # Buttons for the tools, and a legend that fits both.
    show_tab(b, "load")
    assert not b.js("document.querySelector('#toolRow').hidden")
    assert pressed(b) == ["T1"] and text(b, "#toolName") == "Flat 6"
    titles = b.js("[...document.querySelectorAll('#toolRow button')].map((e) => e.title)")
    assert titles == ["Flat 6", "Ball 3"]
    legend = " ".join(text(b, "#legend").split())
    assert "50%" in legend and "100%" in legend and "of the highest load of the same tool" in legend, legend
    assert "mm³" not in legend, legend
    first, scale = bar_titles(b), text(b, "#highest")
    b.shot("tools_first", "#histogramBox")
    b.click("#histogram button:last-child")
    b.wait("document.querySelector('#histLines button') && document.querySelector('.row.marked')")

    # The other tool has bars and a scale of its own.
    b.click("#toolRow button:last-child")
    assert pressed(b) == ["T2"] and text(b, "#toolName") == "Ball 3"
    one_tab_stop(b)
    b.click("#toolRow button:first-child")
    b.click("#toolRow button:last-child")
    assert bar_titles(b) != first
    highest = b.js("""fetch('/api/result/histogram').then((r) => r.json())
        .then((h) => h.tools.map((t) => t.bins.at(-1).to))""")
    assert highest[0] > 5 * highest[1], highest
    assert text(b, "#highest") != scale and text(b, "#highest").startswith(f"{highest[1]:.0f} "), highest
    assert not b.js("document.querySelector('#histLines button, .row.marked')"), "the list of lines stayed"
    b.shot("tools_second", "#histogramBox")

    # A limit on T2 only.
    half = float(f"{highest[1] / 2:.2g}")
    b.click("#slowOn")
    wait_slow(b, {"max_load": {"2": half}, "min_feed": 50})
    assert limited(b) == ["T2"] and over(b) > 0
    assert float(value(b, "#slowRange")) == half
    assert float(b.js("document.querySelector('#slowRange').max")) == highest[1]
    b.shot("tools_limit", "#histogramBox")
    b.click("#toolRow button:first-child")
    assert not b.js("document.querySelector('#slowOn').checked") and over(b) == 0
    assert value(b, "#slowLimit") == "" and disabled(b, "#slowLimit")
    assert value(b, "#slowFeed") == "50" and not disabled(b, "#slowFeed")
    assert b.js("document.querySelector('#slowRange').hidden && document.querySelector('#limitLine').hidden")
    assert b.js("document.querySelector('#slowExpect').hidden") and limited(b) == ["T2"]
    # A limit of its own, and off again.
    b.click("#slowOn")
    both = {"1": float(f"{highest[0] / 2:.2g}"), "2": half}
    wait_slow(b, {"max_load": both, "min_feed": 50})
    assert limited(b) == ["T1", "T2"]
    b.click("#slowOn")
    wait_slow(b, {"max_load": {"2": half}, "min_feed": 50})


    # The report names the tool with a limit, and both come back after a reload.
    b.click("#optimize")
    status(b, "Optimized")
    b.wait("document.querySelector('#report table')")
    assert selected_tab(b) == "optimization"
    report = " ".join(text(b, "#report").split())
    assert "Highest load of T2 before" in report and "Highest load of T2 after" in report, report
    assert "of T1" not in report, report
    b.shot("tools_report")

    b.reload()
    status(b, "Optimized")
    b.wait("document.querySelector('#toolRow button.limited') && document.querySelector('#report table')")
    assert server_job(b)["optimize"]["slow_down"] == {"max_load": {"2": half}, "min_feed": 50}
    show_tab(b, "load")
    assert limited(b) == ["T2"] and pressed(b) == ["T1"]
    b.click("#toolRow button:last-child")
    assert b.js("document.querySelector('#slowOn').checked") and float(value(b, "#slowLimit")) == half

    coarse_voxel(b)

    # A new simulation keeps the chosen tool.
    b.enter(path("stock.shape.Box.z"), 11)
    status(b, "Simulate first")
    b.wait("!document.querySelector('#simulate').disabled")
    b.click("#simulate")
    status(b, "Simulated")
    b.wait("document.querySelector('#histogram button')")
    show_tab(b, "load")
    assert pressed(b) == ["T2"] and b.js("document.querySelector('#slowOn').checked")

    # A picked segment says whose it is.
    b.click("#fit")
    b.frames()
    b.click("#view")
    b.wait("""/^(Segment [0-9]+, line [0-9]+, T[12]:|Untouched)/
        .test(document.querySelector('#pickInfo').textContent)""")
    for scheme in ("light", "dark"):
        b.scheme(scheme)
        b.shot(f"tools_{scheme}")
    b.call("Emulation.setEmulatedMedia", features=[])
    b.click("#slowOn")
    wait_slow(b, None)
    assert limited(b) == []


def coarse_voxel(b):
    """A voxel too coarse for the narrowest tool, the 3 mm ball of two_tools,
    is warned of. Leaves the voxel as it was."""
    hidden = "document.querySelector('#coarse').hidden"
    assert b.js(hidden)
    b.enter(path("voxel"), 0.7)
    b.wait(f"!{hidden}")
    warning = text(b, "#coarse")
    assert "T2, which is 3.00 mm wide" in warning and "Try 0.3 mm" in warning, warning
    b.shot("coarse")
    b.enter("#tool2", "0", "change")
    b.wait(hidden)
    b.enter("#tool2", "1", "change")
    b.wait(f"!{hidden}")
    b.enter(path("voxel"), 0.25)
    b.wait(hidden)


# A slot, and a long way past its end, with an inverse time F on every line.
INVERSE_TIME = """G21 G90
T1 M6
G0 X-10 Y0 Z5
G93
G1 Z-2 F20
G1 X90 F6
G0 Z5
"""


def inverse_time(b, work):
    """A G93 program loads and runs, on a controller that knows G93."""
    gcode_file = work / "inverse_time.nc"
    gcode_file.write_text(INVERSE_TIME)
    tormach = """[...document.querySelector('#machine').options]
        .find(o => o.text.includes('Tormach')).value"""
    b.enter("#machine", b.js(tormach), "change")
    b.files("#file", gcode_file)
    b.wait("document.querySelector('#fileInfo').textContent.includes('inverse_time')")
    b.wait("!document.querySelector('#simulate').disabled")
    b.click("#simulate")
    status(b, "Simulated")
    b.click("#optimize")
    status(b, "Optimized")
    b.wait("document.querySelector('#report table')")


def edited_machine(b):
    """A job whose machine is not the profile of its name, as after an edit of
    the file, shows it as its own."""
    chosen = "document.querySelector('#machine').selectedOptions[0]?.text"
    name = server_job(b)["machine"]["name"]
    assert b.js(chosen) == name
    b.js("""(async () => { const job = await (await fetch('/api/job')).json();
        job.machine.max_rate[0] += 1;
        await fetch('/api/job', {method: 'PUT', body: JSON.stringify(job)}); })()""")
    b.reload()
    status(b, "Simulate first")
    b.wait(f"{chosen} === {json.dumps(name + ' (as in the job)')}")
    assert seen(b, "#machineMark") and "as in the job" in text(b, "#machineMark")

    # The profile can be chosen again.
    profile = b.js(f"[...document.querySelector('#machine').options].find(o => o.text === {json.dumps(name)}).value")
    old = server_job(b)["machine"]["max_rate"][0]
    b.enter("#machine", profile, "change")
    until(b, lambda: server_job(b)["machine"]["max_rate"][0] == old - 1,
          lambda: server_job(b)["machine"])


def in_list(name):
    """A machine's name as the lists show it."""
    mark = " (AI, unverified)"
    return f"{mark[1:]} {name.replace(mark, '')}" if mark in name else name


def options(b, selector):
    return b.js(f"[...document.querySelector('{selector}').options].map((o) => o.text)")


def choose(b, selector, text):
    """Picks the option with this text, as the user does."""
    index = options(b, selector).index(text)
    b.js(f"""(() => {{ const e = document.querySelector('{selector}'); e.selectedIndex = {index};
        e.dispatchEvent(new Event("change", {{bubbles: true}})); }})()""")


def answer(b, button):
    """Clicks a button of the question that is asked: "" or "yes"."""
    b.wait("document.querySelector('#ask[open]')")
    b.click(f"#ask button[value='{button}']")
    b.wait("!document.querySelector('#ask')")


def open_editor(b):
    b.click("#editMachines")
    b.wait("document.querySelector('#machineEditor').open && document.querySelector('#machList').value !== ''")


def editor_open(b):
    return b.js("document.querySelector('#machineEditor').open")


def save_machine(b):
    """Saves what the editor shows, and waits until it says so."""
    b.js("document.querySelector('#machStatus').textContent = ''")
    b.click("#machSave")
    b.wait("document.querySelector('#machStatus').textContent === 'Saved.'")


def job_becomes(b, key, expected):
    """Waits until the machine of the server's job has this value."""
    until(b, lambda: server_job(b)["machine"][key] == expected,
          lambda: (server_job(b)["machine"][key], expected))


def machine_editor(b, work):
    """The dialog of the machine profiles, and what saving does to the job."""
    machines = work / "data/camulator/machines"
    presets = b.js("fetch('/api/presets').then((r) => r.json())")["machines"]
    z1 = read_profile(machines, "makera-z1-pro")
    # Made by hand: a space in the file name, numbers with all their digits.
    odd = dict(presets[1], name="Odd", notes="two\nlines <b>not markup</b>", max_rate=[0.1 + 0.2, 1e-7, 123456.7, 1800.5])
    odd["rotary"] = dict(odd["rotary"], center=[-0.30000000000000004, 123.45678901234567],
                         feed_rule={"extra": 0, "min_radius": 0.1, "rotary_only_max": 1})
    (machines / "My mill.json").write_text(json.dumps(odd))

    choose(b, "#machine", z1["name"])
    job_becomes(b, "max_rate", z1["max_rate"])
    saves_what_was_read(b, machines, presets, z1, odd)
    copies_built_in_ones(b, machines, presets)
    job_machine = makes_new_ones(b, machines, presets)
    keeps_hidden_fields(b, z1)
    saves_every_field(b, machines)
    refuses_wrong_values(b, machines)
    asks_before_discarding(b, machines, odd)
    updates_the_job(b, z1, job_machine)
    deletes_broken_files(b, machines, presets)
    is_used_by_keyboard(b, z1)
    shoot_editor(b, presets, z1)


def read_profile(machines, name):
    """The machine in the file of this name, in the directory of the profiles."""
    return json.loads((machines / f"{name}.json").read_text())


def profile_files(machines):
    return sorted(p.name for p in machines.iterdir())


def saves_what_was_read(b, machines, presets, z1, odd):
    """The list, and that saving changes nothing that the user did not touch.
    `z1` is the Z1's profile and `odd` one made by hand, both in files."""
    open_editor(b)
    own = ["Odd", z1["name"]]
    built = [in_list(m["name"]) for m in presets]
    assert any(name.startswith("(AI, unverified) ") for name in built), built
    assert options(b, "#machList") == own + built
    assert b.js("[...document.querySelectorAll('#machList optgroup')].map((g) => g.label)") == ["Your profiles", "Built in"]
    # The job's profile is shown.
    assert value(b, "#machName") == z1["name"] and not disabled(b, "#machSave")
    # Opening reads the files again, so the list of the panel has the new one.
    assert "Odd" in options(b, "#machine")

    # What the user does not touch is saved as it was, whatever it is.
    for name, file, expected in (("Odd", "My mill", odd), (z1["name"], "makera-z1-pro", z1)):
        choose(b, "#machList", name)
        save_machine(b)
        assert read_profile(machines, file) == expected, read_profile(machines, file)
        assert not b.js("document.querySelector('#machForm b')")
    assert profile_files(machines) == ["My mill.json", "makera-z1-pro.json"]


def copies_built_in_ones(b, machines, presets):
    """Built in ones can be read and copied only."""
    own_count = 2  # before them in the list
    for index, preset in enumerate(presets):
        b.js(f"""(() => {{ const e = document.querySelector('#machList'); e.selectedIndex = {own_count + index};
            e.dispatchEvent(new Event("change", {{bubbles: true}})); }})()""")
        if not index:
            assert disabled(b, "#machSave") and disabled(b, "#machDelete") and not disabled(b, "#machCopy")
            assert b.js("""[...document.querySelector('#machForm').elements].every((e) =>
                e.type === "checkbox" || e.tagName === "SELECT" ? e.disabled : e.readOnly)""")
            assert seen(b, "#machBuiltin")

        # And a copy of each has all of its fields.
        b.click("#machCopy")
        name = f"{preset['name']} (copy)"
        assert value(b, "#machName") == name and not disabled(b, "#machSave")
        assert in_list(name) + " (not saved)" in options(b, "#machList")
        save_machine(b)
        new = [f for f in profile_files(machines) if f not in ("My mill.json", "makera-z1-pro.json")]
        assert len(new) == 1 and re.fullmatch(r"[a-z0-9-]+\.json", new[0]), new
        assert json.loads((machines / new[0]).read_text()) == dict(preset, name=name)
        # At once in the list of the panel.
        assert in_list(name) in options(b, "#machine")

        b.click("#machDelete")
        answer(b, "yes")
        b.wait(f"![...document.querySelector('#machList').options].some((o) => o.text === {json.dumps(in_list(name))})")
        assert profile_files(machines) == ["My mill.json", "makera-z1-pro.json"]
        assert in_list(name) not in options(b, "#machine")


def makes_new_ones(b, machines, presets):
    """New makes a profile with a file of its own, which Delete removes. Leaves
    "frase-2-i", and returns the job's machine, which none of this changes."""
    job_machine = server_job(b)["machine"]
    b.click("#machNew")
    assert b.js("document.activeElement.id") == "machName"
    assert value(b, "#machName") == "New machine"
    b.enter("#machName", "Fräse 2 / <i>")
    save_machine(b)
    new = read_profile(machines, "frase-2-i")
    assert new["name"] == "Fräse 2 / <i>" and new["rotary"]["feed_rule"] == "Path" and new["decimals"] == 3
    assert new["dialect"] == {"drop_turns": None, "return_a": None, "max_line_length": None, "firmware": "Standard"}

    # A second of the same name has a file of its own.
    b.click("#machNew")
    b.enter("#machName", "Fräse 2 / <i>")
    save_machine(b)
    assert read_profile(machines, "frase-2-i-2") == new and read_profile(machines, "frase-2-i") == new
    b.click("#machDelete")
    answer(b, "")
    assert (machines / "frase-2-i-2.json").exists()
    b.click("#machDelete")
    answer(b, "yes")
    b.wait("document.querySelector('#machList').options.length === %d" % (3 + len(presets)))
    assert not (machines / "frase-2-i-2.json").exists()
    assert server_job(b)["machine"] == job_machine
    return job_machine


def keeps_hidden_fields(b, z1):
    """Fields that do not apply are hidden, and what they held is kept."""
    choose(b, "#machList", z1["name"])
    assert seen(b, "#machExtra") and value(b, "#machRule") == "TurnLength"
    b.enter("#machRule", "AllAxes")
    assert not seen(b, "#machExtra")
    b.enter("#machRule", "TurnLength")
    assert value(b, "#machExtra") == "30"
    assert all(seen(b, f"#{i}") for i in ("machA", "machCenterY", "machEndless", "machRule"))


def saves_every_field(b, machines):
    """Every field reaches the file, here that of "frase-2-i"."""
    choose(b, "#machList", "Fräse 2 / <i>")
    for field, entered in (("machNotes", "mine"), ("machX", 2000), ("machY", 2100), ("machZ", 700),
                           ("machA", 3000), ("machDecimals", 4), ("machCenterY", 1.5), ("machCenterZ", -2),
                           ("machDrop", "G92.4 A0 S0"), ("machReturn", "G92.4 A0 R0"), ("machLength", 80)):
        b.enter(f"#{field}", entered)
    b.enter("#machRule", "TurnLength")
    for field, entered in (("machExtra", 20), ("machRadius", 2), ("machOnly", 180)):
        b.enter(f"#{field}", entered)
    assert not seen(b, "#machSeek")
    b.enter("#machFirmware", "Smoothieware")
    assert not seen(b, "#machSeek")
    for box in ("machStraight", "machReversed", "machEndless"):
        b.click(f"#{box}")
    save_machine(b)
    assert read_profile(machines, "frase-2-i") == {
        "name": "Fräse 2 / <i>", "notes": "mine", "max_rate": [2000, 2100, 700, 3000], "rapid_is_straight": True,
        "decimals": 4,
        "rotary": {"center": [1.5, -2], "reversed": True, "endless": True,
                   "feed_rule": {"extra": 20, "min_radius": 2, "rotary_only_max": 180}},
        "dialect": {"drop_turns": "G92.4 A0 S0", "return_a": "G92.4 A0 R0", "max_line_length": 80,
                    "firmware": "Smoothieware"}}, read_profile(machines, "frase-2-i")

    b.enter("#machFirmware", "MakeraCommunity")
    # The seek rate has to be entered.
    b.click("#machSave")
    b.wait("document.querySelector('#machError').textContent.startsWith('Seek rate:')")
    b.enter("#machSeek", 2000)
    b.enter("#machRule", "SurfaceSpeed")
    save_machine(b)
    saved = read_profile(machines, "frase-2-i")
    assert saved["dialect"]["firmware"] == {"MakeraCommunity": {"seek_rate": 2000}}
    assert saved["rotary"]["feed_rule"] == "SurfaceSpeed"

    # Other controllers have no seek rate, and it is kept.
    b.enter("#machFirmware", "Standard")
    assert not seen(b, "#machSeek")
    b.enter("#machFirmware", "MakeraCommunity")
    assert value(b, "#machSeek") == "2000"
    b.enter("#machFirmware", "Standard")
    save_machine(b)
    assert read_profile(machines, "frase-2-i")["dialect"]["firmware"] == "Standard"

    # An emptied optional field means there is none.
    b.enter("#machDrop", "")
    b.enter("#machLength", "")
    save_machine(b)
    emptied = read_profile(machines, "frase-2-i")
    assert emptied["dialect"]["drop_turns"] is None
    assert emptied["dialect"]["max_line_length"] is None


def refuses_wrong_values(b, machines):
    """Errors are shown, and nothing is written."""
    written = read_profile(machines, "frase-2-i")
    for field, entered, words in (("machX", 0, "speed limit of axis X"), ("machX", "", "X:"),
                                  ("machDecimals", 1.5, "Decimals:"), ("machName", " ", "Name: enter a name.")):
        kept = value(b, f"#{field}")
        b.enter(f"#{field}", entered)
        b.click("#machSave")
        b.wait(f"document.querySelector('#machError').textContent.includes({json.dumps(words)})")
        assert read_profile(machines, "frase-2-i") == written
        assert b.js("document.querySelector('#machError').role") == "alert"
        b.enter(f"#{field}", kept)


def asks_before_discarding(b, machines, odd):
    """Unsaved changes are not lost without a question. Ends with the dialog
    closed."""
    b.enter("#machNotes", "changed")
    b.click("#machClose")
    answer(b, "")
    assert editor_open(b)
    b.key("Escape", 27)
    answer(b, "")
    assert editor_open(b)
    shown = value(b, "#machList")
    choose(b, "#machList", "Odd")
    answer(b, "")
    assert value(b, "#machList") == shown and value(b, "#machNotes") == "changed"
    choose(b, "#machList", "Odd")
    answer(b, "yes")
    b.wait("document.querySelector('#machName').value === 'Odd'")
    b.enter("#machNotes", "changed")
    b.click("#machClose")
    answer(b, "yes")
    b.wait("!document.querySelector('#machineEditor').open")
    assert read_profile(machines, "My mill") == odd


def updates_the_job(b, z1, job_machine):
    """The job takes the new values of its profile, and only of its own."""
    choose(b, "#machine", z1["name"])
    job_becomes(b, "max_rate", z1["max_rate"])
    open_editor(b)
    choose(b, "#machList", "Odd")
    b.enter("#machX", 5)
    save_machine(b)
    unsent(b)
    assert server_job(b)["machine"] == job_machine

    choose(b, "#machList", z1["name"])
    b.enter("#machX", 1111)
    b.enter("#machCenterZ", 0.5)
    save_machine(b)
    job_becomes(b, "max_rate", [1111] + z1["max_rate"][1:])
    b.click("#machClose")
    b.wait("!document.querySelector('#machineEditor').open")
    assert b.js("document.querySelector('#machine').selectedOptions[0].text") == z1["name"]
    assert value(b, "#rotaryZ") == "0.5"

    # Back to what it was.
    open_editor(b)
    b.enter("#machX", z1["max_rate"][0])
    b.enter("#machCenterZ", 0)
    save_machine(b)
    job_becomes(b, "max_rate", z1["max_rate"])
    b.click("#machClose")


def deletes_broken_files(b, machines, presets):
    """A file that cannot be read can be deleted. Leaves the dialog open."""
    (machines / "bad.json").write_text("{")
    open_editor(b)
    choose(b, "#machList", "bad (cannot be read)")
    assert "bad.json" in text(b, "#machError") and disabled(b, "#machSave") and disabled(b, "#machCopy")
    b.click("#machDelete")
    answer(b, "yes")
    b.wait("document.querySelector('#machList').options.length === %d" % (3 + len(presets)))
    assert not (machines / "bad.json").exists()


def is_used_by_keyboard(b, z1):
    """Tab goes through the dialog in the order of the page, and stays in it."""
    choose(b, "#machList", z1["name"])
    order = b.js("""[...document.querySelectorAll('#machineEditor :is(select, input, textarea, button)')]
        .filter((e) => !e.disabled && e.getClientRects().length).map((e) => e.id)""")
    assert order[:4] == ["machList", "machNew", "machCopy", "machDelete"] and order[-2:] == ["machSave", "machClose"]
    assert len(order) == 26, order
    b.js("document.querySelector('#machList').focus()")
    walk = ["machList"] + [b.tab() for _ in order[1:]]
    assert walk == order, (walk, order)
    back = [order[-1]] + [b.tab(back=True) for _ in order[1:]]
    assert back == order[::-1], (back, order)

    # The explanations are over the dialog, and Escape closes them first.
    b.js("document.querySelector('#machName').focus()")
    b.tab()
    b.tab()
    assert b.js("document.activeElement.id") == "machX"
    assert "fastest" in open_tips(b)[0]
    assert b.js("""(() => { const t = document.querySelector('.tip:not([hidden])'), r = t.getBoundingClientRect();
        return t.contains(document.elementFromPoint(r.x + r.width / 2, r.y + r.height / 2)); })()""")
    b.key("Escape", 27)
    assert not open_tips(b) and editor_open(b) and not b.js("!!document.querySelector('#ask')")


def shoot_editor(b, presets, z1):
    """What the dialog looks like. Closes it."""
    b.js("document.activeElement.blur()")
    for wide, high in ((1000, 700), (1500, 900)):
        b.resize(wide, high)
        for name, which in (("own", z1["name"]), ("builtin", in_list(presets[1]["name"]))):
            choose(b, "#machList", which)
            b.js("document.querySelector('#machineEditor').scrollTop = 0")
            b.frames()
            b.shot(f"machines_{name}_{wide}")
            assert b.js("""(() => { const d = document.querySelector('#machineEditor');
                return d.scrollWidth <= d.clientWidth; })()"""), (wide, name)
        b.js("document.querySelector('#machineEditor').scrollTop = 10000")
        b.shot(f"machines_end_{wide}")
    b.call("Emulation.clearDeviceMetricsOverride")
    b.click("#machClose")
    b.wait("!document.querySelector('#machineEditor').open")


# The steps. Each has a server of its own with the job it starts from, so that it
# can be run alone.

FLAT6 = {"id": "tool1", "name": "Flat 6", "shape": {"Flat": {"diameter": 6}}}
BALL3 = {"id": "tool2", "name": "Ball 3", "shape": {"Ball": {"diameter": 3}}}
SERVERS = []  # of the step that runs


def fetch(url, method="GET", body=None):
    """A request of the server's API from here, not from the page."""
    data = None if body is None else json.dumps(body).encode()
    request = urllib.request.Request(url, data, method=method)
    with urllib.request.urlopen(request, timeout=30) as response:
        content = response.read()
    return json.loads(content) if content else None


def open_page(b, work, job=None, tools=(FLAT6, BALL3)):
    """A fresh server with these tools and, if given, `job(job, presets)` applied
    to its first job; and the page on it. Returns its address."""
    # The data directory: the profiles of the repository, and the tools.
    data = work / "data"
    machines = data / "camulator/machines"
    machines.mkdir(parents=True)
    for profile in (ROOT / "machines").glob("*.json"):
        shutil.copy(profile, machines)
    (data / "camulator/tools.json").write_text(json.dumps({"tools": list(tools)}))

    server, url = serve(data)
    SERVERS.append(server)
    if job:
        first = fetch(url + "/api/job")
        job(first, fetch(url + "/api/presets"))
        fetch(url + "/api/job", "PUT", first)

    # A port may be used again, and with it what the page has stored.
    b.call("Storage.clearDataForOrigin", origin=url, storageTypes="all")
    b.call("Page.navigate", url=url)
    b.wait("document.querySelector('#memory')?.textContent")  # the last thing to load
    return url


def program(name):
    """The text of a test program."""
    return (DATA / name).read_bytes().decode()


def pocket(job, presets):
    """The 3 axis program, ready to simulate."""
    job.update(gcode=program("gen_3axis_pocket_air.nc"), tools={"1": FLAT6}, voxel=0.25)
    job["stock"].update(shape={"Box": {"x": 60, "y": 40, "z": 10}}, xy_zero=[0, -20])
    job["start"][2] = 30
    job["analysis"]["air_margin"] = 0.25
    job["optimize"]["plunge_feed"] = 150


def run(b, button, word):
    """Clicks Simulate or Optimize and waits until the header says `word`."""
    b.wait(f"!document.querySelector('{button}').disabled")
    b.click(button)
    status(b, word)


def simulate(b):
    """A simulation, with all of its results on the page."""
    run(b, "#simulate", "Simulated")
    b.wait("document.querySelector('#summary table') && document.querySelector('#histogram button')")
    b.wait("!document.querySelector('#viewNote').textContent")


def optimize(b):
    """A simulation and then an optimization, with their results on the page."""
    simulate(b)
    run(b, "#optimize", "Optimized")
    b.wait("document.querySelector('#report table') && !document.querySelector('#save').disabled")


def empty_page(b, work):
    """Without a file nothing runs; the panel and its explanations."""
    open_page(b, work, tools=())
    assert disabled(b, "#simulate") and disabled(b, "#optimize") and disabled(b, "#save")
    sections(b)
    tooltips(b)
    without_webgl(b)


def without_webgl(b):
    """The picture's place says in one sentence why there is none."""
    none = b.call("Page.addScriptToEvaluateOnNewDocument",
                  source="HTMLCanvasElement.prototype.getContext = () => null;")
    b.reload()
    b.wait("""document.querySelector('#viewNote').textContent
        === 'The 3D view needs WebGL2, which this browser does not provide.'""")
    b.call("Page.removeScriptToEvaluateOnNewDocument", identifier=none["identifier"])


def setup(b, work):
    """From nothing to a job that can be simulated: the library, the file, the
    stock, the tool."""
    open_page(b, work, tools=())

    # Two tools into the empty library.
    b.click("#editTools")
    for name, kind, diameter in (("Flat 6", "Flat", 6), ("Ball 3", "Ball", 3)):
        b.click("#libAdd")
        b.enter("#libForm [name=name]", name)
        b.enter("#libForm [name=shape]", kind)
        b.enter("#libForm [name=diameter]", diameter)
    b.enter("#libForm [name=shape]", "TaperedBall")
    b.shot("library")
    b.enter("#libForm [name=shape]", "Ball")
    b.click("#libSave")
    b.wait("!document.querySelector('#library').open")

    # The 3 axis program.
    b.files("#file", DATA / "gen_3axis_pocket_air.nc")
    for name, number in (("stock.shape.Box.x", 60), ("stock.shape.Box.y", 40), ("stock.shape.Box.z", 10),
                         ("stock.xy_zero.0", 0), ("stock.xy_zero.1", -20), ("start.2", 30),
                         ("voxel", 0.25), ("analysis.air_margin", 0.25),
                         ("optimize.plunge_feed", 150)):
        b.enter(path(name), number)
    # The retract height: empty is the recommended one, shown in the field.
    assert b.js("document.querySelector('#retract').value") == ""
    b.wait("document.querySelector('#retract').placeholder !== ''")
    assert server_job(b)["optimize"]["retract_z"] is None
    b.enter("#retract", 7.5)
    b.wait("fetch('/api/job').then((r) => r.json()).then((j) => j.optimize.retract_z === 7.5)")
    b.enter("#retract", "")
    b.wait("fetch('/api/job').then((r) => r.json()).then((j) => j.optimize.retract_z === null)")

    # The program's tool is to be chosen.
    b.wait("document.querySelector('#tool1') !== null")
    assert "T1" in text(b, "#missing") and disabled(b, "#simulate")
    b.enter("#tool1", "0", "change")
    b.wait("!document.querySelector('#simulate').disabled")
    assert "MB" in text(b, "#memory")


def stock_shapes(b, work):
    """Each shape keeps its sizes while the page is open."""
    open_page(b, work, pocket)
    box = lambda: [value(b, s) for s in ("#boxX", "#boxY", "#boxZ")]
    cylinder = lambda: [value(b, s) for s in ("#cylinderLength", "#diameter")]
    b.enter("#shape", "Cylinder", "change")
    # The first time, a shape takes what it can of the other.
    assert cylinder() == ["60", "10"], cylinder()
    b.enter("#diameter", 25)
    b.enter("#shape", "Box", "change")
    assert box() == ["60", "40", "10"], box()
    b.enter("#boxX", 70)
    b.enter("#shape", "Cylinder", "change")
    assert cylinder() == ["60", "25"], cylinder()
    b.enter("#shape", "Box", "change")
    assert box() == ["70", "40", "10"], box()
    until(b, lambda: server_job(b)["stock"]["shape"] == {"Box": {"x": 70, "y": 40, "z": 10}},
          lambda: server_job(b)["stock"])


def simulation(b, work):
    """The results: tabs, slider, colors, histogram, links, the view."""
    open_page(b, work, pocket)
    simulate(b)
    assert "Chuck, clamps and soft jaws are not checked." in text(b, "#results")
    keyboard_tabs(b)
    assert not seen(b, "#serious button") and flag(b, "simulation") == ""
    explained_times(b)

    assert b.js("document.querySelector('#toolRow').hidden") and text(b, "#toolName") == "Flat 6"

    legend_and_slider(b)
    links_to_lines(b)
    shading(b)


def of_the_picture(rows, script):
    """JavaScript that fits the view and runs `script` on `d`, the RGBA bytes of
    the picture's upper `rows` rows."""
    return f"""new Promise((done) => {{
        document.querySelector("#fit").click();
        requestAnimationFrame(() => {{
          const from = document.querySelector("#view"), copy = document.createElement("canvas");
          copy.width = from.width; copy.height = from.height;
          const c = copy.getContext("2d");
          c.drawImage(from, 0, 0);
          const d = c.getImageData(0, 0, copy.width, {rows}).data;
          done((() => {{ {script} }})());
        }});
      }})"""


def legend_and_slider(b):
    """The legend with and without the load colors, and the meshes while the
    slider is dragged."""
    assert not b.js("document.querySelector('#legend').hidden")
    # The legend says what the colors mean, also without the load.
    legend = " ".join(text(b, "#legend").split())
    for words in (f"{highest_load(b):.0f}", "Load", "Cut by G0", "Untouched stock"):
        assert words in legend, legend
    b.shot("legend_load", "#canvasBox")
    b.click("#colorLoad")
    b.shot("legend_plain", "#canvasBox")
    assert b.js("document.querySelector('#loadScale').hidden") and "Cut by G0" not in text(b, "#legend")
    b.click("#colorLoad")
    assert not b.js("document.querySelector('#loadScale').hidden")

    # A dragged slider asks for coarse meshes, one at a time; let go, for a fine one.
    b.requests.clear()
    for at in range(5, 200, 7):
        b.enter("#slider", at)
    b.enter("#slider", 200, "change")
    meshes = lambda: [u for _, u in b.requests if "/mesh" in u]
    until(b, lambda: meshes() and "step=1" in meshes()[-1] and "at=200" in meshes()[-1], meshes)
    assert len(meshes()) <= 29, meshes()


def links_to_lines(b):
    """Histogram, list, view and slider lead to each other."""
    show_tab(b, "load")
    one_tab_stop(b)

    # From a bin of the histogram to a line, and from there to its segments.
    b.click("#histogram button:last-child")
    b.wait("document.querySelector('#histLines button') && document.querySelector('.row.marked')")
    b.click("#histLines button")
    b.wait("document.querySelector('#pickInfo').textContent.startsWith('Line ')")
    b.click("#line20")
    b.wait("document.querySelector('#line20').classList.contains('selected')")
    linked = text(b, "#pickInfo"), text(b, "#sliderText")
    b.key("ArrowDown", 40)
    b.wait("document.querySelector('#line21.selected') !== null")
    b.shot("linked")

    # The middle of the picture is the stock.
    b.enter("#slider", b.js("document.querySelector('#slider').max"), "change")
    b.click("#fit")
    b.frames()
    b.click("#view")
    b.wait("/^(Segment [0-9]+, line|Untouched)/.test(document.querySelector('#pickInfo').textContent)")
    print("line 21:", *linked, "| picked:", text(b, "#pickInfo"))
    b.shot("simulated")


def shading(b):
    """The view is lit so that depths differ, and the wood is as in the legend."""
    # Seen from straight above, different depths have different shades.
    b.click("#colorLoad")
    left, top, width, height = b.rect("#view")
    x, y = left + width / 2, top + height / 2
    # Turned by a drag downwards.
    for event, down in (("mousePressed", 0), ("mouseMoved", 100), ("mouseMoved", 250),
                        ("mouseReleased", 250)):
        b.mouse(event, x, y + down)
    b.frames()
    # How many reds more than 50 pixels have, without the axes in the lower left corner.
    shades = b.js(of_the_picture("copy.height - 100", """
        const seen = {};
        for (let i = 0; i < d.length; i += 4) if (d[i + 3] === 255) seen[d[i]] = (seen[d[i]] || 0) + 1;
        return Object.values(seen).filter((n) => n > 50).length;"""))
    b.shot("above", "#canvasBox")
    print("shades from above:", shades)
    assert shades > 6, shades  # 4 without the depth: two colors, the marked line and its edge
    # The lightest of the untouched stock is about as in the legend, whose color
    # it is from above and turned.
    wood = [185, 165, 135]
    # The lightest red of the pixels with the hue of the wood, darker or lighter.
    lightest_wood = of_the_picture("copy.height", """
        const seen = {};
        for (let i = 0; i < d.length; i += 4) {
          const hue = Math.abs(d[i + 1] / d[i] - 0.89) < 0.02 && Math.abs(d[i + 2] / d[i] - 0.73) < 0.02;
          if (d[i + 3] === 255 && hue) seen[d[i]] = (seen[d[i]] || 0) + 1;
        }
        return Math.max(...Object.keys(seen).filter((red) => seen[red] > 200).map(Number));""")
    for way in ("above", "turned"):
        if way == "turned":
            for event, down in (("mousePressed", 0), ("mouseMoved", -90), ("mouseReleased", -90)):
                b.mouse(event, x, y + down)
            b.frames()
        red = b.js(lightest_wood)
        print(f"lightest wood {way}: {red} of {wood[0]}")
        assert abs(red - wood[0]) <= 0.08 * wood[0], (way, red)


def tool_paths(b, work):
    """Every move that cuts, as far as the slider."""
    open_page(b, work, pocket)
    simulate(b)
    # A hash of the picture, to see whether it changed.
    picture = of_the_picture("copy.height", "return d.reduce((a, v) => (a * 31 + v) | 0, 0);")

    # With the paths the picture is another, and again the same after the slider.
    without = b.js(picture)
    b.click("#paths")
    until(b, lambda: b.js(picture) != without)
    b.shot("paths", "#canvasBox")
    whole = b.js(picture)
    b.enter("#slider", 100, "change")
    until(b, lambda: b.js(picture) != whole)
    b.shot("paths_part", "#canvasBox")
    b.enter("#slider", b.js("document.querySelector('#slider').max"), "change")
    until(b, lambda: b.js(picture) == whole)

    # Only the heaviest.
    buttons = b.js("[...document.querySelectorAll('#percentiles button')].map((e) => e.innerText)")
    assert buttons == ["All", "90", "95", "99", "99.5", "99.9"]
    b.click("#percentiles button:nth-child(4)")
    least = b.js("""fetch("/api/result/segments").then((r) => r.json()).then((s) => {
        const loads = s.load.filter((l, i) => s.class[i] === "Cutting" && !s.rapid[i]);
        return [Math.min(...loads), Math.max(...loads)]; })""")
    shown = float(re.search(r"from ([0-9.]+) mm", text(b, "#pathLoads")).group(1))
    assert least[0] < shown <= least[1] + 1, (least, shown)
    b.shot("paths_heavy")
    assert b.js(picture) not in (whole, without)

    # All again, and then none.
    b.click("#percentiles button:first-child")
    assert b.js(picture) == whole and not text(b, "#pathLoads")
    b.click("#paths")
    until(b, lambda: b.js(picture) == without)


def view_bar(b, work):
    """The bars around the picture, in windows of several sizes."""
    open_page(b, work, pocket)
    simulate(b)
    bar_height(b)


def optimize_and_save(b, work):
    """A run, the saved file, and after a reload everything back."""
    # The file is opened in the page, which then knows its name.
    open_page(b, work, lambda job, presets: (pocket(job, presets), job.update(gcode="")))
    b.files("#file", DATA / "gen_3axis_pocket_air.nc")
    b.wait("document.querySelector('#fileInfo').textContent.includes('pocket_air')")
    optimize(b)
    assert selected_tab(b) == "optimization"
    for name in ("simulation", "load", "optimization"):
        show_tab(b, name)
        b.shot(f"tab_{name}", "#side")
    assert "Verification passed." in text(b, "#report")
    # The same file once more changes nothing.
    # The line about the file is written anew once it has been read.
    b.js("document.querySelector('#fileInfo').textContent = ''")
    b.files("#file", DATA / "gen_3axis_pocket_air.nc")
    b.wait("document.querySelector('#fileInfo').textContent")
    assert not disabled(b, "#simulate") and not disabled(b, "#save")
    b.js("document.querySelector('#gcode').scrollTop = 0")
    b.wait("document.querySelector('#line8 .old.Deleted') && document.querySelector('#line19 .old.Deleted')")
    b.shot("fates")

    # The saved file has the name of the opened one.
    downloads = work / "downloads"
    b.call("Browser.setDownloadBehavior", behavior="allow", downloadPath=str(downloads))
    b.click("#save")
    saved = downloads / "gen_3axis_pocket_air.opt.nc"
    until(b, saved.exists)
    assert saved.stat().st_size > 100, "nothing saved"

    b.click("#after")
    until(b, lambda: any("which=after" in u for _, u in b.requests))
    assert disabled(b, "#slider")
    b.shot("optimized")
    print("report:", " ".join(text(b, "#report").split()))
    show_tab(b, "simulation")
    print("summary:", " ".join(text(b, "#summary").split()))

    b.reload()
    status(b, "Optimized")
    b.wait("document.querySelector('#report table') && document.querySelector('#summary table')")
    b.wait("document.querySelector('#tool1') && document.querySelector('#tool1').value === '0'")
    assert b.js(f"document.querySelector('{path('voxel')}').value") == "0.25"
    assert "gen_3axis_pocket_air.nc: 92 lines" in text(b, "#fileInfo")
    # Another program of the same length is not the file that was opened.
    put_job(b, "job.gcode = job.gcode.replace('X', 'x')")
    b.wait("document.querySelector('#fileInfo').textContent === 'program.nc: 92 lines'")


def load_limit(b, work):
    """Slowing down for load."""
    open_page(b, work, pocket)
    optimize(b)
    slow_down(b)


def library_discard(b, work):
    """Changes to the tool library are not lost without a question."""
    open_page(b, work, pocket)
    b.click("#editTools")
    b.click("#libAdd")
    b.click("#libClose")
    b.wait("document.querySelector('#ask[open]')")
    b.click("#ask button[value='']")
    b.wait("!document.querySelector('#ask')")
    assert b.js("document.querySelector('#library').open"), "closed although told not to"
    b.click("#libClose")
    b.wait("document.querySelector('#ask[open]')")
    b.click("#ask button[value=yes]")
    b.wait("!document.querySelector('#library').open")


def job_tool(b, expected):
    """Waits until the server's job has this T1."""
    until(b, lambda: server_job(b)["tools"]["1"] == expected,
          lambda: (server_job(b)["tools"]["1"], expected))


def edit_tool(b, index, field, entered):
    """Changes a field of a tool of the library, and saves it."""
    b.click("#editTools")
    b.enter("#libList", index, "change")
    b.enter(f"#libForm [name={field}]", entered)
    b.click("#libSave")
    b.wait("!document.querySelector('#library').open")


def library_edit(b, work):
    """A job that has a tool as it was in the library gets the new values."""
    open_page(b, work, pocket)
    edit_tool(b, 0, "diameter", 5)
    job_tool(b, dict(FLAT6, shape={"Flat": {"diameter": 5}}))
    b.wait("document.querySelector('#tool1').value === '0'")
    # A tool that the job does not have.
    edit_tool(b, 1, "diameter", 2)
    unsent(b)
    assert server_job(b)["tools"] == {"1": dict(FLAT6, shape={"Flat": {"diameter": 5}})}
    # A deleted one stays in the job.
    b.click("#editTools")
    b.click("#libDelete")
    b.click("#libSave")
    b.wait("!document.querySelector('#library').open")
    unsent(b)
    assert server_job(b)["tools"]["1"]["shape"] == {"Flat": {"diameter": 5}}
    # One of the same id that was not as in the library is left as it is.
    b.js("""(async () => { const job = await (await fetch('/api/job')).json();
        job.tools["1"] = {id: "tool2", name: "Ball 3", shape: {Ball: {diameter: 2.5}}};
        await fetch('/api/job', {method: 'PUT', body: JSON.stringify(job)}); })()""")
    b.wait("document.querySelector('#tool1').value === 'job'")
    edit_tool(b, 0, "diameter", 4)
    unsent(b)
    assert server_job(b)["tools"]["1"]["shape"] == {"Ball": {"diameter": 2.5}}
    # What the mark says depends on whether the library has a tool of the id.
    assert text(b, "#tools td .warn") == "differs from your library"
    assert options(b, "#tool1")[-1].endswith("(differs from your library)")
    b.click("#editTools")
    b.click("#libDelete")
    b.click("#libSave")
    b.wait("document.querySelector('#tools td .warn').textContent === 'not in your library'")
    assert options(b, "#tool1")[-1].endswith("(not in your library)")


# Tool, field, what is entered, and what is said of it. In a library of a flat
# tool, a V and a tapered ball.
WRONG_TOOLS = [
    (0, "diameter", "", "Diameter (mm): enter a number."),
    (0, "diameter", 0, "Diameter (mm): must be more than 0."),
    (0, "id", "", "Id: enter an id."),
    (2, "id", "tool1", "Id: another tool has this id."),
    (1, "angle", 180, "Included angle (degrees): must be between 0 and 180."),
    (1, "tip_diameter", -1, "Tip diameter (mm): must not be negative."),
    (1, "tip_diameter", 7, "Tip diameter (mm): must not be more than the diameter."),
    (2, "tip_radius", 0, "Tip radius (mm): must be more than 0."),
    (2, "tip_radius", 4, "Tip radius (mm): must not be more than half the diameter."),
]


def wrong_tools(b, work):
    """A tool that cannot be saved is selected, and its field named."""
    tools = [FLAT6,
             {"id": "v", "name": "V", "shape": {"V": {"angle": 60, "tip_diameter": 0.1, "diameter": 6}}},
             {"id": "t", "name": "Taper",
              "shape": {"TaperedBall": {"angle": 10, "tip_radius": 0.5, "diameter": 6}}}]
    open_page(b, work, tools=tools)

    # Each wrong value is said at Save and undone again; nothing is sent.
    b.click("#editTools")
    b.requests.clear()
    for index, field, entered, said in WRONG_TOOLS:
        b.enter("#libList", index, "change")
        kept = value(b, f"#libForm [name={field}]")
        b.enter(f"#libForm [name={field}]", entered)
        # Another tool is looked at when Save is clicked.
        b.enter("#libList", (index + 1) % 3, "change")
        b.click("#libSave")
        assert text(b, "#libError") == said, (field, entered, text(b, "#libError"))
        assert value(b, "#libList") == str(index), (field, entered)
        assert b.js("document.activeElement.name") == field, (field, entered)
        b.enter(f"#libForm [name={field}]", kept)
    assert not any(method == "PUT" for method, _ in b.requests)

    # The list shows "?" for a missing number.
    b.enter("#libList", 0, "change")
    b.enter("#libForm [name=diameter]", "")
    assert options(b, "#libList")[0] == "Flat 6 (flat ? mm)", options(b, "#libList")
    b.click("#libSave")
    b.shot("wrong_tool")
    b.enter("#libForm [name=diameter]", 6)
    b.click("#libSave")
    b.wait("!document.querySelector('#library').open")


def failed_verification(b, work):
    """It cannot be had from outside, so the page is told one."""
    open_page(b, work, pocket)
    simulate(b)
    b.js("""(() => { const real = window.fetch; window.fetch = async (url, options) => {
        const answer = await real(url, options);
        if (url !== "/api/optimized") return answer;
        const body = await answer.json();
        body.report.passed = false;
        return new Response(JSON.stringify(body)); }; })()""")

    # The report and the alerts say so.
    b.click("#optimize")
    b.wait("document.querySelector('#report').textContent.includes('FAILED')")
    b.wait("!document.querySelector('#save').disabled")
    assert flag(b, "optimization") == "bad"
    report = " ".join(text(b, "#report").split())
    for words in ("Voxels left standing or missing below the surface", "Largest such spot"):
        assert words in report, report
    assert not b.js("!!document.querySelector('#report .help')")
    show_tab(b, "load")
    assert seen(b, "#serious button") and "Verification FAILED" in text(b, "#serious")
    show_tab(b, "optimization")

    # Saving asks first.
    b.requests.clear()
    b.click("#save")
    b.wait("document.querySelector('#ask[open]').textContent.includes('FAILED')")
    b.shot("ask")
    b.click("#ask button[value='']")
    # Once the question is gone, a request would have been made.
    b.wait("!document.querySelector('#ask')")
    assert not any("gcode" in url for _, url in b.requests), "saved without consent"
    b.click("#save")
    b.wait("document.querySelector('#ask[open]')")
    b.click("#ask button[value=yes]")
    until(b, lambda: any(u.endswith("gcode?override=true") for _, u in b.requests))
    b.shot("failed_report")


def late_job(b, work):
    """A job that is slow to arrive: until it is there, nothing can be entered,
    as it would be lost when the job fills the fields."""
    open_page(b, work, pocket)
    optimize(b)
    # The page's request of the job is held back.
    slow = b.call("Page.addScriptToEvaluateOnNewDocument", source="""const real = window.fetch;
        window.fetch = (url, options) => url === "/api/job" && (options?.method ?? "GET") === "GET"
            ? new Promise((done) => setTimeout(done, 2000)).then(() => real(url, options))
            : real(url, options);""")
    b.reload()
    status(b, "Loading the job")
    assert b.js("document.querySelector('#lock').disabled"), "the fields are open without a job"
    b.call("Page.removeScriptToEvaluateOnNewDocument", identifier=slow["identifier"])
    b.wait("!document.querySelector('#lock').disabled")
    status(b, "Optimized")


def serious_and_change(b, work):
    """The alerts whatever tab is open, and a change that takes the results away."""
    open_page(b, work, pocket)
    b.wait("!document.querySelector('#simulate').disabled")
    serious(b)

    # A change discards the results.
    b.enter(path("stock.shape.Box.z"), 11)
    status(b, "Simulate first")
    b.wait("!document.querySelector('#summary table') && !document.querySelector('#report table')")
    assert not seen(b, "#serious button") and flag(b, "simulation") == flag(b, "optimization") == ""
    assert disabled(b, "#save") and disabled(b, "#optimize")


def cancel_and_memory(b, work):
    """A long run locks the setup and can be cancelled."""
    open_page(b, work, pocket)
    b.enter(path("stock.shape.Box.z"), 11)
    b.enter(path("voxel"), 0.07)
    margin = b.js(f"document.querySelector('{path('analysis.air_margin')}').value")
    assert margin == "0.07", "the margin follows"
    b.wait("""document.querySelector('#memory').textContent.includes('GB')
        && !document.querySelector('#simulate').disabled""")
    b.click("#simulate")
    b.wait("document.querySelector('#lock').disabled && !document.querySelector('#cancel').disabled")
    b.shot("running")
    b.click("#cancel")
    b.wait("document.querySelector('#message span').textContent === 'Simulation cancelled.'")
    assert not b.js("document.querySelector('#lock').disabled")
    # A change of the job takes the message of the run away.
    assert seen(b, "#message")
    b.enter(path("voxel"), 0.005)
    b.wait("document.querySelector('#message').hidden", 2)
    b.wait("document.querySelector('#memory').className === 'warn'")


def bad_files(b, work):
    """A program that does not parse, and a file that is not text."""
    open_page(b, work, pocket)
    bad = work / "drill.nc"
    bad.write_text("G21 G90\nT1 M6\nG81 X1 Y1 Z-1 R2 F100\n")
    b.files("#file", bad)
    b.wait("document.querySelector('#jobError .goline')")
    assert disabled(b, "#simulate")
    status(b, "Fix the error in the gcode")
    b.click("#jobError .goline")
    b.wait("document.querySelector('#line2.selected') !== null")
    print("bad gcode:", " ".join(text(b, "#jobError").split()))

    latin = work / "latin1.nc"
    latin.write_bytes(b"(Fr\xe4ser)\nG0 X1\n")
    b.files("#file", latin)
    b.wait("document.querySelector('#message').textContent.includes('not UTF-8')")
    assert "drill.nc" in text(b, "#fileInfo")
    # Not the message of a run, so a change of the job leaves it.
    b.enter(path("voxel"), 0.3)
    assert seen(b, "#message")
    one = work / "one.nc"
    one.write_text("G0 X1\n")
    b.files("#file", one)
    b.wait("document.querySelector('#fileInfo').textContent === 'one.nc: 1 line'")


def problem_of(b, selector):
    """What the field says is wrong with it: the texts of the problems that it
    names, after a check that it is marked if it names any."""
    marked, texts = b.js(f"""(() => {{ const e = document.querySelector({json.dumps(selector)});
        const problems = (e.getAttribute('aria-describedby') ?? '').split(' ')
            .filter((id) => id.startsWith('problem'));
        return [e.ariaInvalid, problems.map((id) => document.getElementById(id).innerText)]; }})()""")
    assert marked == "true" or not texts, (selector, marked, texts)
    return " ".join(texts)


def reason(b, button):
    """Why the button is disabled, as a screen reader hears it."""
    return b.js(f"""(() => {{ const e = document.querySelector('{button}');
        const why = document.getElementById(e.getAttribute('aria-describedby'));
        return e.disabled ? why?.textContent : null; }})()""")


def below(b, selector):
    """The field's problem stands below it, in the panel, and can be seen."""
    assert b.js(f"""(() => {{ const field = document.querySelector({json.dumps(selector)});
        const problem = document.getElementById(field.getAttribute('aria-describedby').split(' ')
            .find((id) => id.startsWith('problem')));
        const top = problem.getBoundingClientRect().top;
        return !!problem.closest('#setup') && problem.getClientRects().length > 0
            && top >= field.getBoundingClientRect().bottom - 1; }})()"""), selector


def looks(b, name):
    """Screenshots, light and dark, in a large and a small window."""
    for scheme in ("light", "dark"):
        b.scheme(scheme)
        for wide, high in ((1400, 900), (1000, 700)):
            b.resize(wide, high)
            b.shot(f"{name}_{scheme}_{wide}")
    b.call("Emulation.clearDeviceMetricsOverride")
    b.call("Emulation.setEmulatedMedia", features=[])


def put_job(b, change):
    """Changes the server's job from outside, and so the page's."""
    b.js(f"""(async () => {{ const job = await (await fetch('/api/job')).json();
        {change};
        await fetch('/api/job', {{method: 'PUT', body: JSON.stringify(job)}}); }})()""")


def problems_at_fields(b, work):
    """Each problem of the estimate at its field, and the header says why a
    button is disabled."""
    open_page(b, work, pocket)
    status(b, "Simulate first")
    assert reason(b, "#simulate") is None and reason(b, "#optimize") == "Simulate first"
    voxel, lead = path("voxel"), path("optimize.lead_in")

    # Several at once.
    b.enter(voxel, 100)
    b.enter(lead, 0.1)
    status(b, "Fix the 2 settings marked in red")
    assert "at most 5 mm" in problem_of(b, voxel) and "0.1 mm is risky" in problem_of(b, lead)
    below(b, voxel)
    below(b, lead)
    assert b.js("document.querySelector('#message').hidden")
    assert reason(b, "#simulate") == reason(b, "#optimize") == "Fix the 2 settings marked in red"
    # The explanation of the field stays.
    assert b.js(f"document.querySelector('{voxel}').getAttribute('aria-describedby').split(' ').length") == 2
    looks(b, "problems")

    # A fixed one goes; what stops only Optimize leaves Simulate.
    b.enter(voxel, 0.25)
    status(b, "Fix the setting marked in red")
    assert problem_of(b, voxel) == "" and b.js(f"document.querySelector('{voxel}').ariaInvalid") is None
    assert not disabled(b, "#simulate") and reason(b, "#optimize") == "Fix the setting marked in red"
    b.enter(lead, 1)
    status(b, "Simulate first")
    assert not b.js("!!document.querySelector('#setup .problem, #setup [aria-invalid]')")

    # A field without a number.
    b.enter("#boxX", "")
    status(b, "Fix the setting marked in red")
    assert b.js("document.querySelector('#boxX').ariaInvalid") == "true" and disabled(b, "#simulate")
    b.enter("#boxX", -5)
    b.wait("document.querySelector('#boxX').getAttribute('aria-describedby')?.includes('problem')")
    assert "stock X size" in problem_of(b, "#boxX")
    b.enter("#boxX", 60)
    status(b, "Simulate first")

    # Of the machine: below its list.
    put_job(b, "job.machine.max_rate[0] = 0")
    b.wait("document.querySelector('#machine').ariaInvalid === 'true'")
    assert "speed limit of axis X" in problem_of(b, "#machine")
    below(b, "#machine")
    put_job(b, "job.machine.max_rate[0] = 3000")
    b.wait("document.querySelector('#machine').ariaInvalid !== 'true'")

    # Of a tool: in its row. An unused one has no row: the bar has it.
    put_job(b, "job.gcode = 'G21 G90\\nT1 M6\\nG1 X1 F100\\n'; job.tools['1'].shape.Flat.diameter = -1;"
               "job.tools['7'] = structuredClone(job.tools['1'])")
    b.wait("document.querySelector('#tool1')?.ariaInvalid === 'true'")
    assert "tool T1" in problem_of(b, "#tool1")
    below(b, "#tool1")
    b.wait("document.querySelector('#message span').textContent.includes('tool T7')")
    put_job(b, "delete job.tools['1']; delete job.tools['7']")
    status(b, "Choose a tool for T1")
    b.wait("document.querySelector('#message').hidden")
    assert reason(b, "#simulate") == "Choose a tool for T1"


    put_job(b, "job.gcode = ''")
    status(b, "Open a gcode file")
    assert reason(b, "#simulate") == reason(b, "#optimize") == "Open a gcode file"


def wrong_setup(b, work):
    """A wrong zero is seen before a run in the ranges, and after it in a warning."""
    open_page(b, work, pocket)
    b.wait("!document.querySelector('#ranges').hidden")
    assert text(b, "#programRange") == "-10 to 70" and text(b, "#stockRange") == "0 to 60"
    assert not seen(b, "#ranges .bad")
    never = "The program never touches the stock"
    assert never not in text(b, "#alerts")

    # An X zero far off: the ranges are marked, and a run says that it misses.
    right = value(b, path("stock.xy_zero.0"))
    b.enter(path("stock.xy_zero.0"), 100)
    b.wait("document.querySelector('#ranges').classList.contains('apart')")
    assert text(b, "#stockRange") == "-100 to -40"
    assert seen(b, "#ranges .bad") and "never reaches the stock" in text(b, "#ranges .bad")
    b.js("document.querySelector('#ranges').scrollIntoView({block: 'center'})")
    looks(b, "ranges")

    run(b, "#simulate", never)
    b.wait(f"document.querySelector('#serious .bad')?.textContent.startsWith('{never}')")
    assert "zero" in text(b, "#serious") and not seen(b, "#serious button")
    assert b.js("document.querySelector('#serious').getBoundingClientRect().bottom"
                " <= document.querySelector('#tabs').getBoundingClientRect().top")
    assert disabled(b, "#optimize") and reason(b, "#optimize") == never
    assert not disabled(b, "#simulate") and flag(b, "simulation") == "bad"
    looks(b, "misses")

    # The right zero again.
    b.enter(path("stock.xy_zero.0"), right)
    status(b, "Simulate first")
    b.wait("!document.querySelector('#ranges').classList.contains('apart') && !document.querySelector('#serious .bad')")
    assert not seen(b, "#ranges .bad")
    run(b, "#simulate", "Simulated")
    b.wait("!document.querySelector('#optimize').disabled")

    # Without a feed move there is nothing to show.
    still = work / "still.nc"
    still.write_text("G0 X1\n")
    b.files("#file", still)
    b.wait("document.querySelector('#ranges').hidden")


def job_becomes_saved(b, expected):
    """Waits until the server's job is this one."""
    until(b, lambda: server_job(b) == expected, lambda: server_job(b))


def job_files(b, work):
    """Save job and Open job: the whole setup as a file."""
    open_page(b, work, lambda job, presets: (pocket(job, presets), job.update(gcode="")))
    b.files("#file", DATA / "gen_3axis_pocket_air.nc")
    status(b, "Simulate first")
    first = server_job(b)

    # Save job: the server's job as a file.
    downloads = work / "downloads"
    b.call("Browser.setDownloadBehavior", behavior="allow", downloadPath=str(downloads))
    b.click("#saveJob")
    saved = downloads / "gen_3axis_pocket_air.job.json"
    until(b, saved.exists)
    assert json.loads(saved.read_text()) == first
    b.shot("job_buttons")
    # The button opens the file chooser of the hidden input.
    b.js("document.querySelector('#jobFile').onclick = (e) => { window.chooser = true; e.preventDefault(); }")
    b.click("#openJob")
    b.wait("window.chooser")

    # What the server refuses changes nothing, and says why.
    for name, content, why in (("typo.job.json", json.dumps(dict(first, voxle=1)), "voxle"),
                               ("notes.json", "not json", "not a job file")):
        (work / name).write_text(content)
        b.files("#jobFile", work / name)
        b.wait(f"document.querySelector('#message span').textContent.includes('{name} was not opened')")
        assert why in text(b, "#message") and server_job(b) == first, text(b, "#message")
        assert text(b, "#fileInfo").startswith("gen_3axis_pocket_air.nc")


    # A job file fills the page.
    other = dict(first, gcode="G0 X1\nG0 X2\n", voxel=0.5)
    (work / "part.job.json").write_text(json.dumps(other))
    b.files("#jobFile", work / "part.job.json")
    job_becomes_saved(b, other)
    b.wait("document.querySelector('#fileInfo').textContent === 'part.nc: 2 lines'")
    assert value(b, path("voxel")) == "0.5" and "G0 X2" in text(b, "#gcode")
    assert b.js("document.querySelector('#message').hidden")

    # Dropped on the page, a job is opened as one.
    b.js(f"""(() => {{ const data = new DataTransfer();
        data.items.add(new File([{json.dumps(saved.read_text())}], "again.job.json"));
        document.body.dispatchEvent(new DragEvent("drop", {{bubbles: true, dataTransfer: data}})); }})()""")
    job_becomes_saved(b, first)
    b.wait("document.querySelector('#fileInfo').textContent.startsWith('again.nc: 92')")
    looks(b, "job")


def shows(b, lines):
    """Waits until the list shows this program."""
    b.wait(f"""(() => {{ const lines = {json.dumps(lines)};
        const rows = [...document.querySelectorAll('#gcode .row')];
        const same = (row) => row.querySelector('span').textContent === lines[row.dataset.row];
        return rows.length && rows.every(same)
            && document.querySelector('#gcode > div').style.height
            === `${{18 * lines.length}}px`; }})()""", 10)


def pressed_which(b):
    return b.js("document.querySelector('#which [aria-pressed=true]').id")


def all_rows(b):
    """Every row of the diff, from one end to the other, as [old number, old
    text, new number, new text, changed]; a blank side is null, null. The two
    halves of each row are at the same height."""
    rows = b.js("""(async () => { const list = document.querySelector('#gcode'), found = {};
        const height = parseInt(list.firstElementChild.style.height);
        for (let top = 0; top < height; top += list.clientHeight) {
            list.scrollTop = top;
            list.onscroll();
            for (const row of list.querySelectorAll('.row')) {
                const side = (cell) => cell.classList.contains('blank') ? [null, null]
                    : [cell.querySelector('b').textContent - 1, cell.querySelector('span').textContent];
                const [old, neu] = row.children;
                if (old.offsetTop !== neu.offsetTop || Math.abs(old.offsetWidth - neu.offsetWidth) > 1
                    || row.offsetTop !== 18 * row.dataset.row) return "not aligned";
                found[row.dataset.row] = [...side(old), ...side(neu), row.classList.contains('changed')];
            }
        }
        list.scrollTop = 0;
        return Array.from({length: height / 18}, (_, r) => found[r]); })()""")
    assert rows != "not aligned" and all(rows), rows
    return rows


def selected_row(b):
    return b.js("Number(document.querySelector('#gcode .row.selected')?.dataset.row ?? -1)")


def kept_pairs(runs):
    """{new line: original line} of the kept lines, from the server's runs."""
    pairs, new = {}, 0
    for line, n in runs:
        for step in range(abs(n)):
            if n > 0:
                pairs[new] = line + step
            new += 1
    return pairs


def side_by_side(b, work):
    """After optimizing, the original and the new program are side by side."""
    open_page(b, work, pocket)
    simulate(b)
    assert not b.js("!!document.querySelector('main.diff')") and not seen(b, "#diffBar")
    # The server finds neither here, so the page is told.
    b.js("""(() => { const real = window.fetch; window.fetch = async (url, options) => {
        const answer = await real(url, options);
        if (url !== "/api/optimized") return answer;
        const body = await answer.json();
        body.report.new_rapid_cuts = [3];
        body.report.out_of_bounds = [30];
        return new Response(JSON.stringify(body)); }; })()""")
    run(b, "#optimize", "Optimized")
    b.wait("document.querySelector('main.diff .row.pair') && document.querySelector('#report table')")
    assert seen(b, "#diffBar")

    old = program("gen_3axis_pocket_air.nc").splitlines()
    new = b.js("fetch('/api/optimized/gcode?override=true').then((r) => r.text())").splitlines()
    runs = b.js("fetch('/api/optimized').then((r) => r.json()).then((j) => j.origins)")
    assert old != new

    # Each side has all its lines, in order and with its own numbers.
    rows = all_rows(b)
    assert [r[0] for r in rows if r[0] is not None] == list(range(len(old)))
    assert [r[2] for r in rows if r[2] is not None] == list(range(len(new)))
    assert all(r[0] is None or old[r[0]] == r[1] for r in rows)
    assert all(r[2] is None or new[r[2]] == r[3] for r in rows)
    # Kept lines are on the row of their original; changed rows are those that differ.
    pairs = kept_pairs(runs)
    row_of_new = {r[2]: r for r in rows if r[2] is not None}
    assert all(row_of_new[j][0] == i for j, i in pairs.items())
    assert all(r[4] == (r[1] != r[3]) for r in rows)
    assert any(r[2] is None for r in rows)
    # What happened is said in words, not by color alone.
    assert b.js("""[...document.querySelectorAll('.row.changed .cell:not(.blank) i')]
        .every((e) => e.textContent)""")

    # Runs of changed rows are one change each.
    starts = [i for i, r in enumerate(rows) if r[4] and (i == 0 or not rows[i - 1][4])]
    count = len(starts)
    assert count > 2, count
    counter = lambda: text(b, "#changeCount")
    assert counter() == f"{count} changes", counter()
    b.click("#nextChange")
    assert selected_row(b) == starts[0] and counter() == f"change 1 of {count}"
    b.click("#prevChange")  # there is none before the first
    assert selected_row(b) == starts[0]
    b.click("#nextChange")
    b.click("#nextChange")
    assert selected_row(b) == starts[2] and counter() == f"change 3 of {count}"
    assert seen(b, "#gcode .row.selected")
    b.click("#prevChange")
    assert selected_row(b) == starts[1]
    # The same by keyboard, and the buttons are reached by it.
    b.js("document.querySelector('#gcode').focus()")
    b.key("n", 78)
    assert selected_row(b) == starts[2]
    b.key("p", 80)
    assert selected_row(b) == starts[1]
    assert b.tab(back=True) == "nextChange" and b.tab(back=True) == "prevChange"
    for _ in range(count):
        b.js("document.querySelector('#nextChange').click()")
    assert selected_row(b) == starts[-1] and counter() == f"change {count} of {count}"
    b.shot("diff_last_change")

    # A line chosen on either side: the view follows the original one.
    b.js("document.querySelector('#gcode').scrollTop = 0")
    b.wait("document.querySelector('#line8 .old.Deleted')")
    b.click("#line5 .old")
    b.wait("document.querySelector('#line5.selected')")
    assert text(b, "#pickInfo").startswith("Line 6")
    b.click("#line4 .new")
    b.wait("document.querySelector('#line4.selected')")
    assert text(b, "#pickInfo").startswith("Line 5"), text(b, "#pickInfo")
    b.key("ArrowDown", 40)
    assert selected_row(b) == 5, selected_row(b)  # from the row of line5
    # The rows are drawn anew while the button is down, as when a list still scrolls.
    b.js("document.querySelector('#gcode').scrollTop = 0")
    b.frames()
    x, y = b.js("""(() => { const r = document.querySelector('#line2 .new').getBoundingClientRect();
        return [r.x + 20, r.y + r.height / 2]; })()""")
    b.call("Input.dispatchMouseEvent", type="mousePressed", x=x, y=y, button="left", clickCount=1)
    b.js("document.querySelector('#gcode').dispatchEvent(new Event('scroll'))")
    b.call("Input.dispatchMouseEvent", type="mouseReleased", x=x, y=y, button="left", clickCount=1)
    b.wait("document.querySelector('#line2.selected')", 10)
    b.shot("diff")

    # The stock before and after: both programs stay.
    b.click("#after")
    assert pressed_which(b) == "after" and b.js("!!document.querySelector('main.diff .row.selected')")
    b.click("#before")

    # A line of the new file: its link goes to the right side.
    show_tab(b, "optimization")
    for line in (3, 30):
        links = f"""[...document.querySelectorAll('#report .link')]
            .find((e) => e.textContent === 'line {line + 1}')"""
        b.click("#before")
        b.js(f"{links}.click()")
        b.wait(f"""document.querySelector('.row.selected .new b')?.textContent === '{line + 1}'""")
        assert pressed_which(b) == "after"

    # The lines of the histogram are of the original.
    show_tab(b, "load")
    b.click("#histogram button:last-child")
    b.wait("document.querySelector('.cell.old.marked')")
    assert pressed_which(b) == "before" and not b.js("!!document.querySelector('.cell.new.marked')")
    b.click("#histLines button")
    number = text(b, "#histLines button").split(":")[0]
    b.wait(f"document.querySelector('.row.selected .old b')?.textContent === '{number}'")

    # Two screen widths, light and dark.
    for wide, high in ((1366, 768), (1920, 1080)):
        b.resize(wide, high)
        assert b.js("document.documentElement.scrollWidth <= innerWidth")
        assert b.rect("#center")[2] >= 400, b.rect("#center")
        b.shot(f"diff_{wide}")
        b.scheme("dark")
        b.shot(f"diff_{wide}_dark")
        b.scheme("light")
    b.call("Emulation.clearDeviceMetricsOverride")

    # An edit discards the result: one list again, at the same line.
    b.js("document.querySelector('#gcode').scrollTop = 0")
    b.wait("document.querySelector('#line5 .old')")
    b.click("#line5 .old")
    b.enter(path("voxel"), 0.3)
    b.wait("!document.querySelector('main.diff') && document.querySelector('#line5.selected')")
    assert not seen(b, "#diffBar")
    shows(b, old)
    assert not b.js("!!document.querySelector('#gcode :is(.Deleted, .MadeRapid, .Split)')")

    # Another file while the two are side by side.
    run(b, "#simulate", "Simulated")
    run(b, "#optimize", "Optimized")
    b.wait("document.querySelector('main.diff')")
    one = work / "one.nc"
    one.write_text("G0 X1\n")
    b.files("#file", one)
    shows(b, ["G0 X1"])
    b.wait("!document.querySelector('main.diff') && document.querySelector('#after').disabled")

    # One pass across the stock: more new lines than old, so rows with a new
    # line alone. Choosing one follows the line that it was written for.
    cross = work / "cross.nc"
    cross.write_text("G21 G90 G17\nT1 M6\nM3\nG0 X30 Y-50 Z5\nG0 Z-1\nG1 Y50 F600\nG0 Z5\nM5\n")
    b.files("#file", cross)
    b.wait("document.querySelector('#fileInfo').textContent.includes('cross.nc')")
    run(b, "#simulate", "Simulated")
    run(b, "#optimize", "Optimized")
    b.wait("document.querySelector('main.diff .row')")
    rows = all_rows(b)
    alone = [r for r in rows if r[0] is None]
    assert alone, rows
    b.click(f"#new{alone[-1][2]} .new")
    b.wait(f"document.querySelector('#new{alone[-1][2]}.selected')")
    assert text(b, "#pickInfo").startswith("Line 6"), text(b, "#pickInfo")

    # Nothing to improve: one list.
    slot = work / "slot.nc"
    slot.write_text("G21 G90 G17\nT1 M6\nM3\nG0 X-3 Y0 Z5\nG0 Z-1\nG1 X63 F600\nG0 Z5\nM5\n")
    b.files("#file", slot)
    b.wait("document.querySelector('#fileInfo').textContent.includes('slot.nc')")
    run(b, "#simulate", "Simulated")
    run(b, "#optimize", "Optimized")
    b.wait("document.querySelector('#report').textContent.includes('file is unchanged')")
    assert not b.js("!!document.querySelector('main.diff')") and not seen(b, "#diffBar")

    # A line that is slowed by the F of a line before it has the same text on
    # both sides, and is still a change. The same line kept is none.
    changes = b.js("""import('/diff.js').then(({originsOf, alignLines}) =>
        [[[0, -1], [1, -1]], [[0, -1], [1, 1]]].map((runs) =>
            alignLines(['G1 X1 F600', 'G1 Y2'], ['G1 X1 F80', 'G1 Y2'], originsOf(runs)).changes))""")
    assert changes == [[[0, 1]], [[0, 0]]], changes

    # 500000 lines with a change every hundredth, put into rows.
    took = b.js("""import('/diff.js').then(({originsOf, alignLines}) => {
        const old = Array.from({length: 500000}, (_, i) => `G1 X${i % 9} F600`), neu = [], runs = [];
        for (let i = 0; i < old.length; i += 100) {
            neu.push(...old.slice(i, i + 99), 'G0 X1', 'G1');
            runs.push([i, 99], [i + 99, -2]);
        }
        const start = performance.now();
        const diff = alignLines(old, neu, originsOf(runs));
        return [performance.now() - start, diff.left.length, diff.changes.length]; })""")
    print(f"500000 lines put side by side in {took[0]:.0f} ms")
    assert took[0] < 1000 and took[1:] == [505000, 5000], took


def gcode_colors(b, work):
    """The colors of the words of the gcode list."""
    open_page(b, work, pocket)
    tokens(b, work)


def long_program(b, work):
    """Markup in a file stays text; 286000 lines, dropped on the page."""
    open_page(b, work, pocket)
    b.js("""(() => { const lines = ["(<img src=x onerror=console.error(1)>)", "G21 G90", "T1 M6"];
        for (let i = 0; i < 286000; i++) lines.push(`N${i} G1 X${i % 7}.125 Y-1.5 Z-0.25 A90 F600 (c)`);
        const data = new DataTransfer();
        data.items.add(new File([lines.join("\\n")], "long.nc"));
        document.body.dispatchEvent(new DragEvent("drop", {bubbles: true, dataTransfer: data})); })()""")
    b.wait("document.querySelector('#fileInfo').textContent.includes('286003 lines')")
    b.wait("""document.querySelector('#line0')
        && document.querySelector('#line0').textContent.includes('<img')""")
    b.click("#line3")
    b.key("End", 35)
    b.wait("document.querySelector('#line286002.selected') !== null")
    assert b.js("document.querySelectorAll('.row').length") < 100
    # Drawing the rows after a scroll, the layout included.
    times = b.js("""(() => { const list = document.querySelector('#gcode'), times = [];
        for (let i = 0; i < 41; i++) {
            list.scrollTop = (i * 104729) % (list.scrollHeight - list.clientHeight);
            const start = performance.now();
            list.onscroll();
            list.firstElementChild.lastElementChild.getBoundingClientRect();
            times.push(performance.now() - start);
        }
        return times.sort((a, b) => a - b); })()""")
    print(f"rows of one scroll: median {times[20]:.1f} ms, most {times[-1]:.1f} ms")
    assert times[20] < 8, times


def four_axis(b, work):
    """On the rotary machine: what comes with the program, the Tab key, a run."""
    open_page(b, work, pocket)
    b.files("#file", DATA / "gen_4axis_air_toolchange.nc")
    b.enter("#shape", "Cylinder", "change")
    b.enter("#zzero", "Centerline", "change")
    for name, number in (("stock.shape.Cylinder.length", 40), ("stock.shape.Cylinder.diameter", 20),
                         ("stock.xy_zero.0", 0), ("stock.xy_zero.1", 0), ("start.2", 40), ("voxel", 0.2),
                         ("analysis.air_margin", 0.2)):
        b.enter(path(name), number)
    z1_option = b.js("""[...document.querySelector('#machine').options]
        .find(o => o.text.includes('Z1')).value""")
    b.enter("#machine", z1_option, "change")
    b.wait("document.querySelector('#tool2') !== null")
    offered_presets(b)

    b.enter("#tool1", "0", "change")
    b.enter("#tool2", "1", "change")
    b.wait("!document.querySelector('#simulate').disabled")
    # The Z1 can wind up without limit, and the user can say otherwise.
    assert b.js("document.querySelector('#endless').checked")
    endless = "fetch('/api/job').then((r) => r.json()).then((j) => j.machine.rotary.endless === %s)"
    b.click("#endless")
    b.wait(endless % "false")
    b.click("#endless")
    b.wait(endless % "true")

    tabbing(b)
    optimize(b)
    print("4 axis:", " ".join(text(b, "#report").split()))
    b.shot("rotary")
    b.call("Emulation.setEmulatedMedia", features=[{"name": "prefers-color-scheme", "value": "dark"}])
    show_tab(b, "load")
    b.click("#histogram button:last-child")
    b.js("document.querySelector('#setup').scrollTop = 1000")
    b.frames()
    b.shot("dark")


def offered_presets(b):
    """What comes with the program is offered after the user's own, and marked.
    Leaves the machine as it was."""
    pick = "[...document.querySelector('%s').options]"
    # The size is added only to a name that does not say it.
    tools = options(b, "#tool1")
    assert {"Flat 6 (flat 6 mm)", "6 mm flat (AI, unverified)", "6 mm ball (AI, unverified)",
            "1/8 in flat (AI, unverified) (flat 3.175 mm)",
            "R0.5 mm tapered ball (AI, unverified) (tapered ball 3.175 mm 8°)"} <= set(tools), tools
    preset = b.js(f"{pick % '#tool1'}.find(o => o.text.startsWith('6 mm flat (AI, unverified)')).value")
    b.enter("#tool1", preset, "change")
    assert b.js("document.querySelector('#tool1').selectedOptions[0]?.text.includes('AI, unverified')")
    assert seen(b, "#tools td .warn") and "AI, unverified" in text(b, "#tools td .warn")
    assert b.js(f"{pick % '#machine'}.filter(o => o.text === 'Makera Z1 Pro').length") == 1
    z1 = b.js("document.querySelector('#machine').value")
    tormach = b.js(f"""{pick % '#machine'}
        .find(o => o.text.startsWith('(AI, unverified) Tormach 1100M, microARC 4')).value""")
    b.enter("#machine", tormach, "change")
    b.wait("document.querySelector('#notes').textContent.startsWith('AI, unverified')")
    assert seen(b, "#machineMark") and "AI, unverified" in text(b, "#machineMark")
    # The long notes of a machine are in sight as a whole, or can be scrolled.
    b.click(".field:has(#machine) .help")
    x, y, width, height = b.rect("#notes")
    assert x >= 0 and y >= 0 and x + width <= b.js("innerWidth") and y + height <= b.js("innerHeight")
    b.shot("notes")
    b.key("Escape", 27)
    assert not open_tips(b)
    b.shot("presets")
    b.enter("#machine", z1, "change")


def several_tools(b, work):
    """Each tool has a histogram and a limit of its own."""
    open_page(b, work, pocket)
    two_tools(b, work)


def inverse_time_feed(b, work):
    """A G93 program."""
    open_page(b, work, pocket)
    inverse_time(b, work)


def machine_of_the_job(b, work):
    open_page(b, work, pocket)
    edited_machine(b)


def machine_profiles(b, work):
    open_page(b, work, pocket)
    machine_editor(b, work)


def restart(b, work):
    """A server that was restarted keeps the job, not the results."""
    url = open_page(b, work, lambda job, presets: (pocket(job, presets), job.update(gcode="")))
    b.files("#file", DATA / "gen_3axis_pocket_air.nc")
    optimize(b)
    check_errors(b)

    # The server goes, and comes back at the same address.
    SERVERS[0].kill()
    SERVERS[0].wait()
    status(b, "Disconnected, trying again")
    assert disabled(b, "#simulate") and b.js("document.querySelector('#lock').disabled")
    SERVERS[0], _ = serve(work / "data", url.removeprefix("http://"))
    status(b, "Simulate first")
    assert text(b, "#fileInfo") == "gen_3axis_pocket_air.nc: 92 lines"
    b.wait("!document.querySelector('#summary table, #report table')")
    assert not b.js("!!document.querySelector('#summary table, #report table')")
    b.errors.clear()  # of the time without a server


STEPS = [empty_page, setup, stock_shapes, simulation, tool_paths, view_bar, optimize_and_save, load_limit,
         library_discard, library_edit, wrong_tools, failed_verification, late_job, serious_and_change,
         cancel_and_memory, bad_files, problems_at_fields, wrong_setup, job_files, side_by_side, gcode_colors,
         long_program, four_axis, several_tools, inverse_time_feed, machine_of_the_job, machine_profiles,
         restart]


def check_errors(b):
    """No errors in the console. Chrome logs the 400 of the estimate for a bad
    file or a bad value itself."""
    unexpected = [e for e in b.errors if "status of 400" not in e]
    assert not unexpected, unexpected
    b.errors.clear()


def main():
    names = [step.__name__ for step in STEPS]
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("shots", nargs="?", type=Path, help="directory for screenshots")
    parser.add_argument("--only", choices=names, metavar="NAME", help="one step: " + ", ".join(names))
    args = parser.parse_args()
    global SHOTS
    SHOTS = args.shots

    # One browser for all steps; each step has a directory and a server of its own.
    work = Path(tempfile.mkdtemp(prefix="camulator-ui-"))
    browser = None
    name = None  # of the step that runs, for the message of a failure
    try:
        browser = Browser(work / "chrome")
        for step in STEPS:
            name = step.__name__
            if args.only not in (None, name):
                continue
            print("step", name, flush=True)
            browser.requests.clear()
            browser.call("Emulation.clearDeviceMetricsOverride")
            browser.call("Emulation.setEmulatedMedia", features=[])
            (work / name).mkdir()
            step(browser, work / name)
            check_errors(browser)
            # Away from the page first, so that it does not miss its server.
            browser.call("Page.navigate", url="about:blank")
            stop_servers()
            browser.errors.clear()
        print("passed")
    except BaseException:
        print("FAILED in step", name, flush=True)
        raise
    finally:
        if browser:
            browser.process.kill()
            browser.process.wait()
        stop_servers()
        # Chrome's other processes may still be writing; nothing tells when they are done.
        time.sleep(0.5)
        shutil.rmtree(work, ignore_errors=True)


def stop_servers():
    """Kills the servers of the step."""
    for server in SERVERS:
        server.kill()
        server.wait()
    SERVERS.clear()


if __name__ == "__main__":
    main()
