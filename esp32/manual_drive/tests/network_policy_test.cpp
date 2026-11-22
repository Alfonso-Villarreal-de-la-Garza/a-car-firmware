#include "../NetworkPolicy.h"
#include <assert.h>
#include <stdio.h>

int main() {
  AcarNetwork::Deadline request;
  assert(!request.Expired(5000, 1000));
  request.Start(100);
  assert(!request.Expired(1099, 1000));
  assert(request.Expired(1100, 1000));
  request.Reset();
  assert(!request.Active());
  request.Start(UINT32_MAX - 100);
  assert(!request.Expired(398, 500));
  assert(request.Expired(399, 500));

  AcarNetwork::LatestOnlyWork work;
  assert(work.TryQueue());
  for (unsigned i = 0; i < 10000; ++i) assert(!work.TryQueue());
  assert(work.Queued());
  work.Complete();
  assert(work.TryQueue());
  work.Complete();

  AcarNetwork::WebSocketClients clients;
  assert(!clients.Add(-1));
  assert(clients.Add(10));
  assert(clients.Add(10));
  assert(clients.Count() == 1);
  assert(clients.Add(11));
  assert(!clients.Add(12));
  assert(clients.Count() == 2);
  clients.Remove(10); // A timed-out client releases capacity; no backlog survives.
  assert(clients.Add(12));
  clients.Remove(11);
  clients.Remove(12);
  assert(clients.Count() == 0);
  puts("Network deadline, latest-only backpressure and client-bound tests passed");
}
