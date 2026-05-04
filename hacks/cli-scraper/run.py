import subprocess
import sys
import os
import logging
import difflib
from pathlib import Path
from collections import defaultdict
from scraper import ScrapeConfigs

directory = sys.argv[1]

def main():
    """Main entry point: initializes scraper and runs config scraper for all kinds."""
    logging.basicConfig(
            level=logging.INFO,
            format="%(asctime)s "
            "[%(levelname)s] "
            "%(name)s "
            "%(filename)s:%(lineno)d "
            "%(funcName)s() - "
            "%(message)s",
        )
    scraper = ScrapeConfigs(directory=Path(directory))
    scraper.run()

if __name__ == "__main__":
    main()
