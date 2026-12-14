#pragma once

// Локальный сервисный веб-интерфейс ESP32.
// Сервер работает в собственной задаче ESP-IDF и не обслуживает HTTP в loop().
bool webServerBegin();
