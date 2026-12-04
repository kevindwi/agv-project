export function createAgvSocket({ host = '', onStatus, onTelemetry, onLog, onLatency }) {
  let ws = null;
  let reconnectTimer = null;
  let pingTimer = null;
  let closedByUser = false;
  let targetHost = (host || '').trim();

  function getWsUrl() {
    const proto = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    const resolvedHost = targetHost || window.location.host;
    return `${proto}//${resolvedHost}/ws`;
  }

  function connect() {
    if (reconnectTimer) {
      clearTimeout(reconnectTimer);
      reconnectTimer = null;
    }
    onStatus('CONNECTING');
    ws = new WebSocket(getWsUrl());

    ws.onopen = () => {
      onStatus('ONLINE');
      startPingLoop();
    };

    ws.onmessage = (event) => {
      try {
        const msg = JSON.parse(event.data);
        if (msg.type === 'pong' && msg.client_ts) {
          const rtt = Math.max(1, Math.round(performance.now() - msg.client_ts));
          onLatency(rtt);
        } else if (msg.type === 'telemetry') {
          onTelemetry(msg);
        } else if (msg.type === 'log') {
          onLog(msg);
        }
      } catch (err) {
        console.error('Invalid WS payload:', err);
      }
    };

    ws.onclose = () => {
      stopPingLoop();
      onStatus('OFFLINE');
      onLatency(null);
      if (!closedByUser) {
        reconnectTimer = setTimeout(connect, 1500);
      }
    };

    ws.onerror = () => {
      ws?.close();
    };
  }

  function startPingLoop() {
    stopPingLoop();
    send({ type: 'ping', client_ts: performance.now() });
    pingTimer = setInterval(() => {
      send({ type: 'ping', client_ts: performance.now() });
    }, 2000);
  }

  function stopPingLoop() {
    if (pingTimer) {
      clearInterval(pingTimer);
      pingTimer = null;
    }
  }

  function send(payload) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(payload));
    }
  }

  function reconnect(newHost) {
    targetHost = (newHost || '').trim();
    stopPingLoop();
    if (reconnectTimer) {
      clearTimeout(reconnectTimer);
      reconnectTimer = null;
    }
    if (ws) {
      ws.onclose = null;
      ws.close();
      ws = null;
    }
    closedByUser = false;
    connect();
  }

  function destroy() {
    closedByUser = true;
    stopPingLoop();
    if (reconnectTimer) clearTimeout(reconnectTimer);
    ws?.close();
  }

  connect();

  return { send, reconnect, destroy };
}
