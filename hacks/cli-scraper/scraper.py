import subprocess
import sys
import os
import logging
import difflib
import yaml
import glob
from pathlib import Path
from collections import defaultdict

# Kinds to skip when scraping all configs
KINDS_TO_IGNORE = {
    "VDA5050LayoutDefinition",
    "NotificationChannel.GoogleChat",
    "NotificationChannel.Email",
}

# Table header words from "inorbit list kinds" - never treat as kind names
KIND_HEADER_WORDS = frozenset({"name", "kind", "type", "names", "kinds"})

DOC_BASE_URL = "https://developer.inorbit.ai/doc#configuring-"
DOC_BASE_URL_NO_FRAGMENT = "https://developer.inorbit.ai/doc"

# Normalized kind names (lowercase, no spaces/dots) for special doc URL rules
TRAFFIC_MANAGEMENT_KINDS = frozenset({"trafficzone", "trafficzonetype"})
DOC_ONLY_KINDS = frozenset({"spatialannotation", "spatialtransformation"})


def _kind_to_doc_slug(kind: str) -> str:
    """Convert kind name to doc anchor slug: lowercase, spaces and dots to hyphens."""
    return kind.lower().replace(" ", "-").replace(".", "-")


def _doc_url_for_kind(kind: str) -> str:
    """Return the documentation URL for a kind; traffic zone(s) -> traffic-management, spatial -> /doc."""
    normalized = kind.lower().replace(" ", "").replace(".", "")
    if normalized in TRAFFIC_MANAGEMENT_KINDS:
        return f"{DOC_BASE_URL}traffic-management"
    if normalized in DOC_ONLY_KINDS:
        return DOC_BASE_URL_NO_FRAGMENT
    return f"{DOC_BASE_URL}{_kind_to_doc_slug(kind)}"


README_TEMPLATE = """## {kind} Definitions

Documentation: [{kind} Definitions]({doc_url})
"""


class ScrapeConfigs:
    def __init__(self, directory: Path):
        """Initialize scraper with directory path and setup logging.
        Args:
            directory: Path to the directory where the configs will be saved.
        """
        self.logger = logging.getLogger(self.__class__.__name__)
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)

    def run_command(self, cmd: list[str]) -> str:
        """Execute shell command and return stdout, exit on error.
        Args:
            cmd: List of strings representing the command to execute.
        Returns:
            stdout: Standard output of the command.
        Raises:
            SystemExit: If the command returns a non-zero exit code."""
        result = subprocess.run(
            cmd,
            capture_output=True,
            text=True
        )
        if result.returncode != 0:
            self.logger.info(result.stderr)
            sys.exit(1)
        return result.stdout

    def run_command_allow_failure(self, cmd):
        """Run command; return (True, stdout) on success, (False, stderr) on failure."""
        result = subprocess.run(cmd, capture_output=True, text=True)
        if result.returncode != 0:
            return False, result.stderr or result.stdout or ""
        return True, result.stdout

    def list_kinds(self) -> list[str]:
        """Fetch all available kind names from CLI.
        Returns:
            List of kind names (strings).
        """
        raw = self.run_command(["inorbit", "list", "kinds"])
        kinds = []
        for line in raw.splitlines():
            line = line.strip()
            if not line:
                continue
            # Handle YAML list style
            if line.startswith("-"):
                line = line[1:].strip()
            # Skip table header / separator lines
            if line.startswith("---") or line.startswith("|"):
                continue
            # Use last column (typical table: index or label then kind name).
            # If only one column, same as first.
            parts = line.split()
            if not parts:
                continue
            # Prefer a token that looks like a kind (PascalCase or contains dot)
            candidate = None
            for part in (parts[-1], *parts[:-1]):  # try last first, then others
                p = part.strip()
                if p and p.lower() not in KIND_HEADER_WORDS:
                    candidate = p
                    if "." in p or (p[0].isupper() if p else False):
                        break
            if candidate:
                kinds.append(candidate)
        self.logger.debug("Raw 'inorbit list kinds' output:\n%s", raw)
        self.logger.debug("Parsed kinds: %s", kinds)
        return list(dict.fromkeys(kinds))  # preserve order, remove dupes

    def scrape_kind(self, kind: str) -> bool:
        """Fetch all configs of the given kind and write to {kind}/{kind}.yaml + README. Returns True if ok."""
        ok, raw_data = self.run_command_allow_failure(
            ["inorbit", "get", "config", "--kind", kind, "--all", "--yaml"]
        )
        if not ok:
            self.logger.warning("Skipping kind %s: %s", kind, raw_data.strip() or "command failed")
            return False
        kind_dir = self.directory / kind
        kind_dir.mkdir(parents=True, exist_ok=True)
        yaml_path = kind_dir / f"{kind}.yaml"
        yaml_path.write_text(raw_data, encoding="utf-8")
        readme_path = kind_dir / "README.md"
        doc_url = _doc_url_for_kind(kind)
        readme_path.write_text(
            README_TEMPLATE.format(kind=kind, doc_url=doc_url), encoding="utf-8"
        )
        self.logger.info("Wrote %s and %s", yaml_path, readme_path)
        return True

    def run(self) -> None:
        """List all kinds, filter ignored ones, and scrape each to {kind}/{kind}.yaml with README."""
        kinds = self.list_kinds()
        to_scrape = [k for k in kinds if k not in KINDS_TO_IGNORE]
        self.logger.info(
            "Scraping %d kinds (ignoring %s)",
            len(to_scrape),
            sorted(KINDS_TO_IGNORE),
        )
        for kind in to_scrape:
            self.logger.info("Scraping kind: %s", kind)
            self.scrape_kind(kind)
