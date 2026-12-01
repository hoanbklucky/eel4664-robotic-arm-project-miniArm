"""Publish miniArm scores to GitHub from an instructor's computer."""

import base64
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import shutil
import subprocess
import webbrowser

HOST = "127.0.0.1"
PORT = 8765
ORIGIN = f"http://{HOST}:{PORT}"
FILE_API = "repos/hoanbklucky/eel4664-robotic-arm-project-miniArm/contents/competition/bracket-results.json"
BRANCH = "main"
MAX_BODY = 16_384
PAGE = Path(__file__).with_name("bracket.html")


class GithubError(Exception):
    pass


def github_file(**changes):
    args = ["gh", "api", "--hostname", "github.com", FILE_API]
    payload = None
    if changes:
        args += ["--method", "PUT", "--input", "-"]
        payload = json.dumps({"branch": BRANCH, **changes})
    else:
        args += ["--method", "GET", "-f", f"ref={BRANCH}"]
    try:
        process = subprocess.run(
            args, input=payload, capture_output=True, text=True, timeout=20, check=False
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        raise GithubError("GitHub could not be reached. Check your connection and retry.") from error
    if process.returncode:
        # Keep CLI output and credentials out of browser responses.
        if "HTTP 409" in process.stderr or "HTTP 422" in process.stderr:
            raise GithubError("GitHub rejected the update. Refresh and check for another score change.")
        raise GithubError("GitHub access failed. Check gh auth status and repository write access.")
    try:
        return json.loads(process.stdout)
    except ValueError as error:
        raise GithubError("GitHub returned an unreadable response.") from error


def current_results():
    info = github_file()
    try:
        return json.loads(base64.b64decode(info["content"])), info["sha"]
    except (KeyError, TypeError, ValueError) as error:
        raise GithubError("The published results file could not be read.") from error


def valid_snapshot(snapshot):
    return isinstance(snapshot, dict) and all(
        key in {str(match) for match in range(1, 13)} and isinstance(result, dict)
        for key, result in snapshot.items()
    )


class Handler(BaseHTTPRequestHandler):
    def respond(self, status, body, content_type="application/json; charset=utf-8"):
        payload = body.encode() if isinstance(body, str) else json.dumps(body).encode()
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        if self.headers.get("Host") != f"{HOST}:{PORT}":
            self.respond(HTTPStatus.FORBIDDEN, {"error": "Use the local instructor address."})
        elif self.path == "/":
            html = PAGE.read_text(encoding="utf-8").replace(
                "const localPublisher = false;", "const localPublisher = true;", 1
            )
            self.respond(HTTPStatus.OK, html, "text/html; charset=utf-8")
        elif self.path == "/results":
            try:
                results, _ = current_results()
                self.respond(HTTPStatus.OK, results)
            except GithubError as error:
                self.respond(HTTPStatus.BAD_GATEWAY, {"error": str(error)})
        else:
            self.respond(HTTPStatus.NOT_FOUND, {"error": "Page not found."})

    def do_POST(self):
        if (self.headers.get("Host") != f"{HOST}:{PORT}" or
                self.headers.get("Origin") != ORIGIN):
            self.respond(HTTPStatus.FORBIDDEN, {"error": "Open the local instructor bracket to publish."})
            return
        if self.path != "/results":
            self.respond(HTTPStatus.NOT_FOUND, {"error": "Page not found."})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= MAX_BODY or self.headers.get_content_type() != "application/json":
                raise ValueError
            request = json.loads(self.rfile.read(length))
            base, results = request["base"], request["results"]
            if not valid_snapshot(base) or not valid_snapshot(results):
                raise ValueError
        except (KeyError, TypeError, ValueError):
            self.respond(HTTPStatus.BAD_REQUEST, {"error": "The bracket sent invalid results."})
            return

        try:
            current, sha = current_results()
            if current == results:
                self.respond(HTTPStatus.OK, current)
                return
            if current != base:
                self.respond(HTTPStatus.CONFLICT, {
                    "error": "Published scores changed. Reload them before entering this result again."
                })
                return
            content = json.dumps(results, indent=2) + "\n"
            github_file(
                sha=sha,
                content=base64.b64encode(content.encode()).decode(),
                message="Publish miniArm competition scores",
            )
            self.respond(HTTPStatus.OK, results)
        except GithubError as error:
            self.respond(HTTPStatus.BAD_GATEWAY, {"error": str(error)})


def main():
    if not shutil.which("gh"):
        raise SystemExit("Install GitHub CLI, then run gh auth login before starting the bracket.")
    with ThreadingHTTPServer((HOST, PORT), Handler) as server:
        print(f"Instructor bracket: {ORIGIN}/\nKeep this terminal open while scoring.", flush=True)
        webbrowser.open(ORIGIN + "/")
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
