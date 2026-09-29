"""Pure AMCL freshness policy used by the HTTP navigation layer.

This module deliberately contains no ROS imports.  It separates the policy
question (is a sample too old to trust?) from the mechanism that asks AMCL for
a no-motion update.  Keeping those concerns separate prevents a navigation
request from becoming an accidental localization refresh button.
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class AmclFreshnessDecision:
    """Result of evaluating one AMCL pose sample age."""

    usable: bool
    should_refresh: bool
    hard_stale: bool
    reason: str


def evaluate_amcl_freshness(age_sec, soft_max_age_sec, hard_max_age_sec):
    """Classify AMCL sample age into fresh, soft-stale, or hard-stale.

    A soft-stale sample may still be used when covariance and map->base_link TF
    are healthy.  It requests a background/no-motion refresh but does not reject
    a navigation command.  A hard-stale sample is rejected.
    """
    age = max(0.0, float(age_sec))
    soft = max(0.0, float(soft_max_age_sec))
    hard = max(soft, float(hard_max_age_sec))

    if age <= soft:
        return AmclFreshnessDecision(
            usable=True,
            should_refresh=False,
            hard_stale=False,
            reason=f'AMCL pose fresh ({age:.2f}s)',
        )
    if age <= hard:
        return AmclFreshnessDecision(
            usable=True,
            should_refresh=True,
            hard_stale=False,
            reason=(
                f'AMCL pose soft-stale ({age:.2f}s > {soft:.2f}s); '
                'refresh requested while TF/covariance remain authoritative'),
        )
    return AmclFreshnessDecision(
        usable=False,
        should_refresh=True,
        hard_stale=True,
        reason=f'AMCL pose hard-stale ({age:.2f}s > {hard:.2f}s)',
    )
