"""Requests to the map and weather services, with patience for busy ones."""

import json
from collections.abc import Callable
from time import sleep
from typing import Any, Protocol
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode, urlsplit
from urllib.request import Request, urlopen

USER_AGENT = "Motor Lab route import"
# Open-Meteo weighs a call by its number of points and allows 600 per minute, so
# a long route exceeds the minute's budget. The budget refills a minute later.
RATE_LIMIT_WAIT_S = 61
RATE_LIMIT_RETRIES = 3
Fetch = Callable[[str, dict[str, Any]], Any]


class ImportProgress(Protocol):
    """Called with an import step, its work done and total, and a note."""

    def __call__(
        self,
        step: str,
        done: int | None = None,
        total: int | None = None,
        note: str | None = None,
    ) -> None: ...


class ImportFailed(ValueError):
    """A provider could not supply the route data."""


class RateLimited(ImportFailed):
    """A provider refused the request because too many came in too fast."""


def ignore_progress(
    step: str,
    done: int | None = None,
    total: int | None = None,
    note: str | None = None,
) -> None:
    """Default import progress callback that does nothing."""


def fetch_json(url: str, params: dict[str, Any]) -> Any:
    """GET a JSON document, raising ImportFailed with the provider's reason."""
    request = Request(f"{url}?{urlencode(params)}", headers={"User-Agent": USER_AGENT})
    try:
        with urlopen(request, timeout=30) as response:
            return json.load(response)
    except HTTPError as error:
        try:
            reason = json.load(error).get("reason") or error.reason
        except (ValueError, AttributeError):
            reason = error.reason
        failure = RateLimited if error.code == 429 else ImportFailed
        raise failure(f"{url.split('/')[2]} refused the request: {reason}") from error
    except (URLError, TimeoutError) as error:
        raise ImportFailed(
            f"{url.split('/')[2]} could not be reached: {error}"
        ) from error


def fetch_patiently(
    fetch: Fetch, url: str, params: dict[str, Any], notify: Callable[[str], None]
) -> Any:
    """Fetch, waiting out a provider's rate limit a few times before failing."""
    for attempt in range(RATE_LIMIT_RETRIES + 1):
        try:
            reply = fetch(url, params)
        except RateLimited as error:
            # Waiting a few minutes does not bring back an hourly or daily quota.
            used_up = any(quota in str(error) for quota in ("Hourly", "Daily"))
            if used_up or attempt == RATE_LIMIT_RETRIES:
                raise
            # Count down each second so the wait shows progress.
            for left in range(RATE_LIMIT_WAIT_S, 0, -1):
                notify(
                    f"{urlsplit(url).hostname} rate limit reached. "
                    f"Retrying in {left} s."
                )
                sleep(1)
        else:
            if attempt:
                notify("")
            return reply
