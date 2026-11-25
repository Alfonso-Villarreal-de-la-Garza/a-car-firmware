#include "../NetworkPolicy.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static void ContentSecurityPolicy() {
  char policy[AcarNetwork::kContentSecurityPolicyBytes];
  assert(AcarNetwork::BuildContentSecurityPolicy(policy, sizeof(policy), 192, 168, 4, 1));
  const char expected[] =
      "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; "
      "img-src 'self' data:; connect-src 'self' ws://192.168.4.1 ws://acar.local; "
      "frame-ancestors 'none'; base-uri 'self'; form-action 'self'";
  assert(strcmp(policy, expected) == 0);
  assert(strstr(policy, "ws:*") == nullptr);
  assert(strstr(policy, "ws://*") == nullptr);
  assert(AcarNetwork::BuildContentSecurityPolicy(policy, sizeof(policy), 10, 0, 1, 42));
  assert(strstr(policy, "connect-src 'self' ws://10.0.1.42 ws://acar.local;") != nullptr);
  assert(strstr(policy, "192.168.4.1") == nullptr);
  assert(AcarNetwork::BuildContentSecurityPolicy(policy, sizeof(policy), 255, 255, 255, 255));
  assert(strstr(policy, "ws://255.255.255.255 ws://acar.local;") != nullptr);
  const size_t longest = strlen(policy);
  assert(longest + 1U <= sizeof(policy));
  assert(AcarNetwork::BuildContentSecurityPolicy(policy, longest + 1U, 255, 255, 255, 255));
  struct Guarded { unsigned char before; char value[16]; unsigned char after; } tiny;
  memset(&tiny, 0xA5, sizeof(tiny));
  assert(!AcarNetwork::BuildContentSecurityPolicy(tiny.value, sizeof(tiny.value), 1, 2, 3, 4));
  assert(tiny.value[0] == '\0');
  assert(tiny.before == 0xA5 && tiny.after == 0xA5);
  assert(!AcarNetwork::BuildContentSecurityPolicy(policy, longest, 255, 255, 255, 255));
  assert(policy[0] == '\0');
  assert(!AcarNetwork::BuildContentSecurityPolicy(nullptr, 0, 0, 0, 0, 0));
}

static void ReusedHttpSocketHandshake() {
  AcarNetwork::Deadline receive, transmit;
  AcarNetwork::BeginReceive(receive, transmit, 100);
  assert(receive.Active());
  assert(!transmit.Active());
  transmit.Start(120); // Previous HTTP response.
  receive.Reset(); // Production BeginResponse marks that request as complete.
  assert(transmit.Expired(900, AcarNetwork::kResponseTimeoutMs));

  // A WebSocket upgrade arrives on the reused connection. IDF writes the 101
  // response before calling the application handler: it needs a fresh budget.
  AcarNetwork::BeginReceive(receive, transmit, 900);
  assert(!transmit.Active());
  transmit.Start(920); // The same lazy start used by BoundedSend.
  assert(!transmit.Expired(920, AcarNetwork::kResponseTimeoutMs));
  AcarNetwork::BeginReceive(receive, transmit, 1400); // Partial-header progress.
  assert(!transmit.Expired(1419, AcarNetwork::kResponseTimeoutMs));
  assert(transmit.Expired(1420, AcarNetwork::kResponseTimeoutMs));
  assert(!receive.Expired(1899, AcarNetwork::kRequestTimeoutMs));
  assert(receive.Expired(1900, AcarNetwork::kRequestTimeoutMs));

  receive.Reset();
  AcarNetwork::BeginReceive(receive, transmit, UINT32_MAX - 100U);
  assert(!transmit.Active());
  transmit.Start(UINT32_MAX - 50U);
  AcarNetwork::BeginReceive(receive, transmit, 100U);
  assert(!transmit.Expired(448U, AcarNetwork::kResponseTimeoutMs));
  assert(transmit.Expired(449U, AcarNetwork::kResponseTimeoutMs));
  assert(!receive.Expired(898U, AcarNetwork::kRequestTimeoutMs));
  assert(receive.Expired(899U, AcarNetwork::kRequestTimeoutMs));
}

int main() {
  ContentSecurityPolicy();
  ReusedHttpSocketHandshake();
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
  puts("Network CSP, HTTP-to-WebSocket deadlines, latest-only backpressure and client-bound tests passed");
}
