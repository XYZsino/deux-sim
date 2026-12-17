"""Simulator sidebar for sending revisions through the ROS bridge."""
from threading import Lock
import time
from uuid import uuid4


class TaskPanel:
    def __init__(self, gui, tools):
        self.lock = Lock()
        self.click = None
        self.episode = None
        self.displayed = None
        self.waiting = None
        with gui.add_folder("Task Manager Simulator", expand_by_default=False):
            self.status = gui.add_markdown("Manager 연결 대기")
            self.current = gui.add_text("Current Skill", "", disabled=True)
            skill = gui.add_dropdown("Skill", options=(*sorted(tools), "deliver_order", "deliver_mochi"))
            add = gui.add_button("+ Add Skill")
            self.steps = gui.add_text("New Plan", "", multiline=True, hint="한 줄에 도구 ID 또는 JSON 한 개")
            self.submit = gui.add_button("Submit New Revision", disabled=True)
            self.stop = gui.add_button("Clear and Stop", color="red", disabled=True)
            self.result = gui.add_text("요청 결과", "", disabled=True, multiline=True)

        @add.on_click
        def append(_):
            self.steps.value = (self.steps.value.rstrip() + "\n" + skill.value).lstrip()

        self.submit.on_click(lambda _: self.queue("execute_list"))
        self.stop.on_click(lambda _: self.queue("clear_and_stop"))

    def queue(self, mode):
        steps = [s.strip() for s in self.steps.value.splitlines() if s.strip()] if mode == "execute_list" else []
        if not steps and mode == "execute_list":
            self.result.value = "실행할 단계를 추가하세요."
            return
        with self.lock:
            if mode == "clear_and_stop" or (not self.click and not self.waiting):
                self.click = self.displayed, time.monotonic(), mode, steps

    def refresh(self, manager):
        online = manager and time.monotonic() - manager["received"] < 1
        self.displayed = (manager["episode"], manager["revision"], manager["session"]) if online else None
        if online:
            if self.episode != manager["episode"]:
                self.episode = manager["episode"]
                self.waiting = None
                self.result.value = ""
            rev = manager["revision"]
            text = f"**{manager['state'].upper()}** · Revision {rev} → {rev + 1}"
        else:
            text = "Manager 연결 대기"
        if self.status.content != text:
            self.status.content = text
        self.current.value = manager["step"] if online and manager["state"] in ("running", "preempting") else ""
        if self.waiting:
            plan_id, revision, sent = self.waiting
            reply = manager.get("reply") if manager else None
            if (reply and reply["plan_id"] == plan_id
                    and (not reply.get("accepted") or manager["revision"] >= revision)):
                self.result.value = f"Rev {revision} · {reply['message']}"
                self.waiting = None
            elif time.monotonic() - sent > 3:
                self.result.value = f"Rev {revision} · 응답 미확인. 관제 웹에서 확인하세요."
                self.waiting = None
        self.submit.disabled = not online or bool(self.waiting or self.click)
        self.stop.disabled = not online

    def take(self, manager, session):
        with self.lock:
            if self.waiting or not self.click:
                return None
            displayed, sent, mode, steps = self.click
            self.click = None
        now = time.monotonic()
        stop = mode == "clear_and_stop"
        if (not displayed or not manager or now - sent > (4 if stop else 1) or now - manager["received"] > 1
                or manager["session"] != session or displayed[2] != session or displayed[0] != manager["episode"]
                or (not stop and displayed[1] != manager["revision"])):
            self.result.value = "상태가 변경되었거나 연결이 끊겼습니다. 다시 확인하세요."
            return None
        revision = manager["revision"] + 1
        plan_id = "gui-rev-" + uuid4().hex
        self.waiting = plan_id, revision, now
        self.result.value = f"Rev {revision} · 응답 대기"
        return dict(episode_id=manager["episode"], robot_id="deux", plan_id=plan_id,
                    list_revision=revision, mode=mode, steps=steps)
