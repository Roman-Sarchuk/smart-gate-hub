const express = require('express');
const path = require('path');
const { SerialPort } = require('serialport');

// ============================================================================
// ГЛОБАЛЬНІ НАЛАШТУВАННЯ (легко редагувати)
// ============================================================================

const CONFIG = {
  HTTP_PORT: Number(process.env.PORT) || 3000,
  SERIAL_PATH: process.env.SERIAL_PORT || '/dev/ttyUSB0',
  SERIAL_BAUD_RATE: 9600,
  SERIAL_RECONNECT_MS: 3000,
  MAX_LOG_ENTRIES: 80,

  // Імітація бази дозволених номерів для POST /api/mock/plate
  MOCK_ALLOWED_PLATES: ['BC1234AA', 'AA0001KA', 'KA7777BB'],
  MOCK_SCAN_DELAY_MS: 1500 // Пауза в стані RECOGNIZING перед рішенням
};

// ============================================================================
// СТАН СЕРВЕРА ТА ЛОГИ
// ============================================================================

const hardwareState = {
  serialConnected: false,
  serialPath: CONFIG.SERIAL_PATH,
  state: 'UNKNOWN',
  distanceCm: null,
  lastEvent: null,
  lastPlate: null,
  updatedAt: null
};

const logs = [];
let port = null;
let serialLineBuffer = '';
let pendingMockTimer = null;

function addLog(direction, message) {
  const entry = {
    time: new Date().toLocaleTimeString('uk-UA', { hour12: false }),
    direction, // 'TX' | 'RX' | 'SYS'
    message
  };
  logs.push(entry);
  if (logs.length > CONFIG.MAX_LOG_ENTRIES) {
    logs.shift();
  }
  console.log(`[${entry.time}] [${direction}] ${message}`);
}

// ============================================================================
// SERIAL-МІСТОК З АВТОПЕРЕПІДКЛЮЧЕННЯМ
// ============================================================================

function parseArduinoLine(line) {
  const clean = line.trim();
  if (!clean) return;

  hardwareState.updatedAt = new Date().toISOString();

  if (clean.startsWith('DIST:')) {
    const val = Number(clean.slice(5));
    hardwareState.distanceCm = Number.isNaN(val) ? null : val;
    return; // Не засмічуємо основний лог телеметрією дистанції кожні 500 мс
  }

  addLog('RX', clean);

  if (clean.startsWith('STATE:')) {
    hardwareState.state = clean.slice(6);
  } else if (clean.startsWith('EVENT:')) {
    hardwareState.lastEvent = clean.slice(6);
  }
}

function connectSerial() {
  if (port && port.isOpen) return;

  addLog('SYS', `Спроба підключення до ${CONFIG.SERIAL_PATH} (${CONFIG.SERIAL_BAUD_RATE} baud)...`);

  port = new SerialPort({
    path: CONFIG.SERIAL_PATH,
    baudRate: CONFIG.SERIAL_BAUD_RATE,
    autoOpen: false
  });

  port.open((err) => {
    if (err) {
      hardwareState.serialConnected = false;
      addLog('SYS', `Не вдалося відкрити порт: ${err.message}. Повтор через ${CONFIG.SERIAL_RECONNECT_MS / 1000} с`);
      setTimeout(connectSerial, CONFIG.SERIAL_RECONNECT_MS);
      return;
    }

    hardwareState.serialConnected = true;
    addLog('SYS', `Порт ${CONFIG.SERIAL_PATH} відкрито`);

    // Arduino Uno перезавантажується при відкритті Serial -> запитуємо статус після паузи
    setTimeout(() => {
      sendSerialCommand('CMD:STATUS', true);
    }, 2200);
  });

  port.on('data', (chunk) => {
    serialLineBuffer += chunk.toString('utf8');
    let newlineIdx;
    while ((newlineIdx = serialLineBuffer.indexOf('\n')) !== -1) {
      const line = serialLineBuffer.slice(0, newlineIdx);
      serialLineBuffer = serialLineBuffer.slice(newlineIdx + 1);
      parseArduinoLine(line);
    }
  });

  port.on('close', () => {
    hardwareState.serialConnected = false;
    hardwareState.state = 'DISCONNECTED';
    addLog('SYS', `Порт ${CONFIG.SERIAL_PATH} закрито. Перепідключення...`);
    setTimeout(connectSerial, CONFIG.SERIAL_RECONNECT_MS);
  });

  port.on('error', (err) => {
    addLog('SYS', `Помилка Serial: ${err.message}`);
  });
}

function sendSerialCommand(cmd, silent = false) {
  if (!port || !port.isOpen) {
    if (!silent) addLog('SYS', `Команду ${cmd} відхилено: Arduino не підключено`);
    return false;
  }

  port.write(`${cmd}\n`, (err) => {
    if (err) {
      addLog('SYS', `Помилка запису ${cmd}: ${err.message}`);
    }
  });

  if (!silent) addLog('TX', cmd);
  return true;
}

// ============================================================================
// EXPRESS REST API
// ============================================================================

const app = express();
app.use(express.json());
app.use(express.static(path.join(__dirname, 'public')));

// Допоміжна функція для прямих команд
function registerGateCommandRoute(routePath, serialCmd) {
  app.post(routePath, (req, res) => {
    if (pendingMockTimer) {
      clearTimeout(pendingMockTimer);
      pendingMockTimer = null;
    }

    const ok = sendSerialCommand(serialCmd);
    if (!ok) {
      return res.status(503).json({
        ok: false,
        error: `Порт ${CONFIG.SERIAL_PATH} не підключено`
      });
    }
    return res.json({ ok: true, command: serialCmd });
  });
}

// Статус заліза, телеметрія та логи
app.get('/api/status', (req, res) => {
  res.json({
    ...hardwareState,
    allowedPlates: CONFIG.MOCK_ALLOWED_PLATES,
    logs
  });
});

// Прямі команди керування шлагбаумом
registerGateCommandRoute('/api/gate/scan', 'CMD:SCAN');
registerGateCommandRoute('/api/gate/allow', 'CMD:ALLOW');
registerGateCommandRoute('/api/gate/deny', 'CMD:DENY');
registerGateCommandRoute('/api/gate/unknown', 'CMD:UNKNOWN');
registerGateCommandRoute('/api/gate/force-open', 'CMD:FORCE_OPEN');
registerGateCommandRoute('/api/gate/force-close', 'CMD:FORCE_CLOSE');
registerGateCommandRoute('/api/gate/reset', 'CMD:RESET');
registerGateCommandRoute('/api/gate/status', 'CMD:STATUS');

// Очищення логів у панелі
app.post('/api/logs/clear', (req, res) => {
  logs.length = 0;
  res.json({ ok: true });
});

// Імітація камери/OCR: перевіряє номер і проходить сценарій SCAN -> рішення
app.post('/api/mock/plate', (req, res) => {
  const rawPlate = typeof req.body?.plate === 'string' ? req.body.plate.trim().toUpperCase() : '';
  const simulateScan = req.body?.simulateScan !== false;

  if (!port || !port.isOpen) {
    return res.status(503).json({ ok: false, error: 'Arduino не підключено' });
  }

  if (pendingMockTimer) {
    clearTimeout(pendingMockTimer);
    pendingMockTimer = null;
  }

  hardwareState.lastPlate = rawPlate || 'UNKNOWN';

  let decisionCmd = 'CMD:DENY';
  let decisionLabel = 'DENIED';

  if (!rawPlate || rawPlate === 'UNKNOWN') {
    decisionCmd = 'CMD:UNKNOWN';
    decisionLabel = 'MANUAL_REVIEW';
  } else if (CONFIG.MOCK_ALLOWED_PLATES.includes(rawPlate)) {
    decisionCmd = 'CMD:ALLOW';
    decisionLabel = 'ALLOWED';
  }

  if (simulateScan) {
    addLog('SYS', `Камера бачить авто -> сканування (${CONFIG.MOCK_SCAN_DELAY_MS} мс)...`);
    sendSerialCommand('CMD:SCAN');

    pendingMockTimer = setTimeout(() => {
      pendingMockTimer = null;
      addLog('SYS', `OCR результат: "${hardwareState.lastPlate}" -> ${decisionLabel}`);
      sendSerialCommand(decisionCmd);
    }, CONFIG.MOCK_SCAN_DELAY_MS);
  } else {
    addLog('SYS', `OCR (миттєво): "${hardwareState.lastPlate}" -> ${decisionLabel}`);
    sendSerialCommand(decisionCmd);
  }

  return res.json({
    ok: true,
    plate: hardwareState.lastPlate,
    decision: decisionLabel,
    simulatedScanDelayMs: simulateScan ? CONFIG.MOCK_SCAN_DELAY_MS : 0
  });
});

// ============================================================================
// ЗАПУСК СЕРВЕРА
// ============================================================================

app.listen(CONFIG.HTTP_PORT, () => {
  addLog('SYS', `Mock Testing Server запущено: http://localhost:${CONFIG.HTTP_PORT}`);
  connectSerial();
});