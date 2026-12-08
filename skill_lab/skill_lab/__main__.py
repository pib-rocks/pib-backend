"""python -m skill_lab: run the service (host, port and log level from skill_lab.yaml)."""

import uvicorn

from .config import settings


def main() -> None:
    s = settings()
    uvicorn.run("skill_lab.api:app", host=s.get("service.host", "0.0.0.0"), port=int(s.get("service.port", 8090)),
                root_path=s.get("service.root_path", ""), log_level=s.get("service.log_level", "info"))


if __name__ == "__main__":
    main()
