#include "../BtLinkGuard.h"
#include <assert.h>
#include <stdio.h>

using BtLinkGuard::ClassicInquiryStopRetry;

int main() {
  ClassicInquiryStopRetry retry;
  assert(!retry.Pending() && !retry.Confirmed() && !retry.Due(100));
  retry.Arm(100);
  for (unsigned attempt = 0; attempt < 40; ++attempt) {
    uint32_t now = 100 + attempt * 50;
    assert(retry.Due(now));
    retry.Attempted(now);
    // Neither a zero API return nor a synthetic GAP completion is controller
    // proof. Pending remains set until an actual EXIT completion or expiry.
    assert(retry.Pending() && !retry.Confirmed() && !retry.Due(now));
    if (attempt == 20) retry.Arm(now); // A busy start event cannot renew a window.
  }
  assert(!retry.Due(2099) && !retry.Expire(2099));
  assert(retry.Expire(2100) && !retry.Pending() && !retry.Confirmed());
  assert(!retry.Expire(2101) && !retry.Due(100000));

  // A new observed periodic start gets one fresh bounded window. A failed
  // EXIT is explicit unknown; BTstack's host-idle transition isn't proof.
  retry.Arm(3000);
  retry.Attempted(3000);
  retry.ExitComplete(12);
  assert(!retry.Pending() && !retry.Confirmed() && !retry.Due(3050));
  retry.Arm(4000);
  retry.Attempted(4000);
  retry.ExitComplete(0);
  assert(!retry.Pending() && retry.Confirmed() && !retry.Due(4050));
  retry.Arm(5000); // A later start invalidates the prior confirmation.
  assert(retry.Pending() && !retry.Confirmed() && retry.Due(5000));

  ClassicInquiryStopRetry wrapping;
  const uint32_t start = UINT32_MAX - 1000;
  wrapping.Arm(start);
  assert(wrapping.Due(start));
  wrapping.Attempted(start);
  assert(!wrapping.Due(start + 49) && wrapping.Due(start + 50));
  assert(!wrapping.Expire(start + 1999));
  assert(wrapping.Expire(start + 2000) && !wrapping.Due(start + 2000));
  puts("Classic inquiry stop retry checks passed");
  return 0;
}
