const aedes = require('aedes')();
const net = require('net');
const websocket = require('ws');

// TCP MQTT BROKER (port 1883)
const tcpServer = net.createServer(aedes.handle);
const TCP_PORT = 1883;

tcpServer.listen(TCP_PORT, function () {
  console.log("🚀 MQTT Broker started on TCP port", TCP_PORT);
});

// WEBSOCKET MQTT BROKER (port 8888)
const WS_PORT = 8888;

const wsServer = new websocket.Server({ port: WS_PORT });
wsServer.on('connection', function (ws) {
  const stream = websocket.createWebSocketStream(ws);
  aedes.handle(stream);
});

console.log("🌐 MQTT over WebSocket running on port", WS_PORT);

// Debug logs
aedes.on('client', (client) => {
  console.log("Client connected:", client.id);
});

aedes.on('clientDisconnect', (client) => {
  console.log("Client disconnected:", client.id);
});

aedes.on('publish', (packet, client) => {
  if (client) {
    console.log(`Message from ${client.id} → ${packet.topic}: ${packet.payload}`);
  }
});
