#!/usr/bin/env python3
"""Value-free secret scan used before every GitHub push.

usage:  secret_scan.py <file-with-paths>|- [private-literal ...]
Prints FILE:LINE TYPE only (never the matched value); exit 1 if anything is found.
"-" scans stdin (e.g. `git diff --cached | secret_scan.py -`).
"""
import os
import re
import sys

PATTERNS = [
    ("private_key_block", re.compile(rb"-----BEGIN (?:RSA |EC |DSA |OPENSSH |ENCRYPTED |PGP )?PRIVATE KEY")),
    ("github_token", re.compile(rb"\b(?:gh[pousr]_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{40,})")),
    ("aws_access_key", re.compile(rb"\b(?:AKIA|ASIA)[0-9A-Z]{16}\b")),
    ("slack_token", re.compile(rb"\bxox[abprs]-[A-Za-z0-9-]{10,}")),
    ("openai_or_anthropic_key", re.compile(rb"\bsk-(?:ant-)?[A-Za-z0-9_-]{20,}")),
    ("google_api_key", re.compile(rb"\bAIza[0-9A-Za-z_-]{35}\b")),
    ("jwt", re.compile(rb"\beyJ[A-Za-z0-9_-]{10,}\.eyJ[A-Za-z0-9_-]{10,}\.[A-Za-z0-9_-]{10,}")),
    ("azure_storage_or_sas", re.compile(rb"(?:AccountKey=[A-Za-z0-9+/=]{20,}|SharedAccess" rb"Signature=|[?&]sig=[A-Za-z0-9%+/=]{20,})")),
    ("labelstudio_style_token", re.compile(rb"(?i)\bToken [0-9a-f]{40}\b")),
    ("assigned_secret", re.compile(rb"(?i)\b(?:password|passwd|pwd|secret|client_secret|api[_-]?key|access[_-]?token"
                                   rb"|auth[_-]?token|bearer)\b[\"']?\s*[:=]\s*[\"']?(?!\s|\$|<|\{|None|null|true|false"
                                   rb"|\"\"|'')[^\s\"',;]{8,}")),
    ("azure_subscription_context", re.compile(rb"(?i)subscriptions?/?[\"': =]*[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}"
                                              rb"-[0-9a-f]{4}-[0-9a-f]{12}")),
]
NAME_FLAGS = re.compile(r"(^|/)(id_rsa|id_ed25519|id_ecdsa|[^/]*\.pem|[^/]*\.key|\.env(\..*)?|credentials(\.[a-z]+)?"
                        r"|\.netrc|\.git-credentials|pushpak_spot)$")


def scan(label, data, extra, out):
    for i, line in enumerate(data.split(b"\n"), 1):
        for name, rx in PATTERNS:
            if rx.search(line):
                out.append(f"{label}:{i} {name}")
        for k, lit in enumerate(extra):
            if lit and lit in line:
                out.append(f"{label}:{i} private_literal_{k}")


def main(argv):
    extra = [a.encode() for a in argv[2:]]
    out = []
    if argv[1] == "-":
        scan("<stdin>", sys.stdin.buffer.read(), extra, out)
    else:
        for p in open(argv[1]).read().splitlines():
            if NAME_FLAGS.search(p):
                out.append(f"{p}:0 sensitive_filename")
            if os.path.isfile(p):
                scan(p, open(p, "rb").read(), extra, out)
    for o in out:
        print(o)
    print(f"# findings: {len(out)}", file=sys.stderr)
    return 1 if out else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
