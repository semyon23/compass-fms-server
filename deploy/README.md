# Развёртывание fms

## Настройки стенда

После сборки один раз создайте локальную копию [шаблона](fms_config.example.yaml).
Команды выполняйте из корня проекта.

```bash
cp -n deploy/fms_config.example.yaml deploy/fms_config.yaml
install -d -m 700 deploy/credentials
```

Укажите в копии адреса, порты и логины площадки. Для брокера на порту 1884
измените `mqtt.tcp.port` с 1883 на 1884. Этот адрес читают и Dispatch, и
симулятор. Шаблон открывает HTTP и gRPC служб только на локальном интерфейсе.
Для удалённого клиента укажите нужный интерфейс в `listen` и доступный ему
адрес в `host`. Порт у службы и клиентов общий. После изменения портов
отдельно согласуйте конфигурацию nginx и внешних служб.

Создайте файлы секретов в каталоге `credentials` рядом с рабочим YAML.
Для каждого пароля запишите одну строку без кавычек, задайте режим `0600`.
Локальная копия настроек и этот каталог исключены из Git.

| Файл | Кто читает |
|---|---|
| `postgresql_password` | Database под ролью `postgresql.username` |
| `mqtt_dispatch_password` | Dispatch под именем `fleet_dispatch.mqtt_username` |
| `mqtt_simulator_password` | Симулятор под именем `mqtt.username` из профиля роботов |

Для Database можно использовать `postgresql_passfile` в формате libpq с правами `0600`.
Выберите один источник пароля PostgreSQL. Пароли в YAML не поддерживаются.
На изолированном тестовом брокере на `127.0.0.1` с анонимным доступом
задайте обоим клиентам пустое имя пользователя `""`. Им файлы паролей не нужны.

## Стенд одной командой

Для проверки настроек без подключения к сети и базе выполните

```bash
deploy/run-stand.sh --check-config
```

Для запуска подготовьте PostgreSQL, Mosquitto и nginx. Нужны `grpcurl`, `jq`,
`curl` и `pgrep`. Скрипт проверяет все четыре конфигурации до старта первого процесса.

```bash
deploy/run-stand.sh
```

Скрипт ждёт статус gRPC `SERVING` у Database и Dispatch. Отдельно проверяет
у Dispatch подтверждение подключения MQTT. После запуска Control проверяет
`status=OK` в `/api/health` напрямую и через шлюз. Затем запускает симулятор.
Сигнал Ctrl+C или выход одного из процессов останавливает всю группу.
Готовность служб сама по себе не даёт разрешения на движение.

- `--config FILE` выбирает общий YAML стенда. По умолчанию это `deploy/fms_config.yaml`.
- `--robots FILE` выбирает [профиль роботов](../robot_simulation/config/robot_simulator.yaml).
- `BUILD_DIR` указывает каталог сборки, по умолчанию `cmake-build-debug`.
- `LOG_DIR` указывает каталог журналов, по умолчанию `~/fms_logs`.
- Автономная проверка скрипта с имитацией процессов выполняется командой `bash deploy/tests/test-run-stand.sh`.

При прямом запуске три программы читают `/etc/compass-fms/fms_config.yaml`
или путь из `--config FILE`. Симулятор принимает этот же файл через
`--fms-config FILE`. Ключ `--config FILE` у симулятора выбирает профиль роботов.
Прежние переменные окружения служб не задают рабочие параметры.
Control получает пороги зарядки и предельную скорость из паспорта робота.
Задайте минимальный зазор в `fleet_control.traffic.minimum_robot_gap_m`.
Параметр `fleet_control.traffic.start_position_tolerance_m` задаёт радиус старта в метрах.
При отсутствии ключа Control применяет 0,30 м. Ноль требует совпадения с центром.
Меняйте значение при обслуживании и перезапускайте Control.
Для первого узла каждого нового заказа Control ограничивает обе полуоси допуска карты
этим радиусом и передаёт результат в `allowedDeviationXY`. Симулятор читает его из заказа.
Проверки на остальных узлах и рёбрах сохраняют свои допуски.
Загрузчик принимает старый блок `fleet_control.legacy` для совместимости. На планирование он не влияет.

## Шлюз nginx

Всё, что нужно браузеру, — с одного адреса `http://<машина>:8080/`. Шлюз [`nginx/fms.conf`](nginx/fms.conf)
раздаёт UI и разводит запросы так, как требует контракт UI (раздел 1):

| Запрос | Куда |
|---|---|
| `/` | редирект на `/fleet-manager/` |
| `/fleet-manager/*` | собранный UI из `/opt/fms/www/fleet-manager` |
| `GET /api/fms/*` | fleet_database, `127.0.0.1:8002` — только чтение |
| остальное `/api/*` | fleet_control, `127.0.0.1:8003` — действия и `/api/health` |
| `/mqtt` | mosquitto, WebSocket-listener `127.0.0.1:9001` — живая поза роботов |

UI и API с одного адреса — CORS браузеру не нужен, а наружу открыт один порт 8080.

Установка (Ubuntu / WSL):

```bash
sudo apt install nginx
```

```bash
sudo cp deploy/nginx/fms.conf /etc/nginx/conf.d/fms.conf
```

```bash
sudo nginx -t && sudo service nginx restart
```

Проверка — через шлюз отвечают оба сервиса:

```bash
curl -s -w '\n' http://127.0.0.1:8080/api/health
```

```bash
curl -s -w '\n' http://127.0.0.1:8080/api/fms/robots
```

Первая команда отвечает fleet_control (`{"services": …, "status": "OK"}`), вторая — fleet_database (список роботов).

Сейчас в шлюзе нет проверки JWT: открывать порт 8080 наружу нельзя, только в локальной сети стенда.
Позже — проверка JWT и Docker-образы сервисов.

### Веб-UI

UI собирается в его репозитории (`npm ci && npm run build`, нужен Node.js 20+) — где угодно, хоть на другой
машине. Результат — папка `dist/`, её содержимое кладётся в `/opt/fms/www/fleet-manager`:

```bash
sudo mkdir -p /opt/fms/www/fleet-manager && sudo cp -r <путь к dist>/. /opt/fms/www/fleet-manager/
```

Поверх `config.js` из сборки — конфиг для шлюза [`ui/config.js`](ui/config.js): адрес API и брокера он берёт
из адреса страницы, править под машину не нужно.

```bash
sudo cp deploy/ui/config.js /opt/fms/www/fleet-manager/config.js
```

В нём вписать пароль пользователя брокера `fleet-ui` (`mqttPassword`):

```bash
sudo nano /opt/fms/www/fleet-manager/config.js
```

Проверка — UI отдаётся, глубокая ссылка тоже открывает UI:

```bash
curl -s -o /dev/null -w '%{http_code}\n' http://127.0.0.1:8080/fleet-manager/robots
```

Ответ `200`. В браузере — `http://<машина>:8080/`; в шапке UI индикатор MQTT зелёный, роботы двигаются на Live Map.
Новая сборка UI — снова скопировать `dist/` и `config.js`, перезапускать nginx не нужно.

**WSL.** Порты внутри WSL с других машин не видны. Либо пробросить 8080 на Windows (PowerShell от администратора):

```powershell
netsh interface portproxy add v4tov4 listenport=8080 listenaddress=0.0.0.0 connectport=8080 connectaddress=<IP WSL>
```

```powershell
New-NetFirewallRule -DisplayName "fms 8080" -Direction Inbound -Protocol TCP -LocalPort 8080 -Action Allow
```

(`<IP WSL>` — `hostname -I` внутри WSL; он меняется после перезапуска WSL), либо с ноутбука — SSH-туннель
на один порт и UI по `http://localhost:8080/`:

```bash
ssh -N -L 8080:127.0.0.1:8080 -p <порт SSH> <пользователь>@<машина>
```

## MQTT-брокер (mosquitto)

Конфиг [`mosquitto/fms.conf`](mosquitto/fms.conf) и права [`mosquitto/fms.acl`](mosquitto/fms.acl):

| Порт | Кто | Протокол |
|---|---|---|
| `1883` | роботы, fleet_dispatch, симулятор | MQTT |
| `9001` | веб-UI через шлюз (`/mqtt`), только `127.0.0.1` | MQTT over WebSocket |

Вход только по логину и паролю, у каждого — свои топики:

| Пользователь | Кто | Права |
|---|---|---|
| `fleet-dispatch` | fleet_dispatch | читает `state`, `visualization`, `connection`, `factsheet` роботов; пишет `order`, `instantActions`, а `connection` и `factsheet` — чтобы стирать retained-сообщения удалённого робота |
| `fleet-control` | fleet_control | пишет `fms/v1/#` — события fms для UI (позже) |
| `fleet-ui` | веб-UI | только чтение: `visualization`, `connection` роботов и `fms/v1/#` |
| `fms-dev` | симулятор и тесты | все топики роботов — только на стенде |
| `<serialNumber>` | настоящий робот | только свои топики (`%u` в ACL) |

Установка (Ubuntu / WSL):

```bash
sudo apt install mosquitto mosquitto-clients
```

Конфиг fms заменяет основной `mosquitto.conf` целиком (рядом со стандартным из `conf.d` он не запустится:
`Duplicate persistence_location`). Старый — в копию:

```bash
sudo cp /etc/mosquitto/mosquitto.conf /etc/mosquitto/mosquitto.conf.orig
```

```bash
sudo cp deploy/mosquitto/fms.conf /etc/mosquitto/mosquitto.conf && sudo cp deploy/mosquitto/fms.acl /etc/mosquitto/fms.acl
```

Пользователи. Пароль каждый раз спрашивается в терминале; в git и в логах его быть не должно. `-c` — только для первого
пользователя, он создаёт файл:

```bash
sudo mosquitto_passwd -c /etc/mosquitto/passwd fleet-dispatch
```

```bash
sudo mosquitto_passwd /etc/mosquitto/passwd fleet-ui
```

```bash
sudo mosquitto_passwd /etc/mosquitto/passwd fms-dev
```

Права на файлы и перезапуск:

```bash
sudo chown mosquitto:mosquitto /etc/mosquitto/passwd /etc/mosquitto/fms.acl && sudo chmod 0600 /etc/mosquitto/passwd /etc/mosquitto/fms.acl
```

```bash
sudo service mosquitto restart
```

На стенде, где порт 1883 занят (WSL с `netsh portproxy`), в `/etc/mosquitto/mosquitto.conf` поставить `listener 1884`.

**Анонимный доступ допустим только на изолированном тестовом брокере.** При таком доступе любой клиент может читать и публиковать сообщения.
Для обоих локальных клиентов укажите пустые логины, как описано выше.
Для этого режима в конфигурации брокера включите анонимный доступ и отключите проверку паролей и прав.

```bash
sudo sed -i 's/^allow_anonymous false/allow_anonymous true/; s/^password_file/#password_file/; s/^acl_file/#acl_file/' /etc/mosquitto/mosquitto.conf
```

Проверка — UI читает позицию, но не может отправить order (подставьте свои пароли):

```bash
mosquitto_sub -h 127.0.0.1 -p 1883 -u fleet-ui -P '<пароль fleet-ui>' -t 'amr/v3/+/+/visualization' -v -W 5
```

```bash
mosquitto_sub -h 127.0.0.1 -p 1883 -u fms-dev -P '<пароль fms-dev>' -t 'amr/v3/+/+/order' -v
```

и во втором терминале — публикация от имени UI, которая **не должна** дойти до подписчика выше:

```bash
mosquitto_pub -h 127.0.0.1 -p 1883 -u fleet-ui -P '<пароль fleet-ui>' -t 'amr/v3/ktc/amr1/order' -m '{}'
```

Доступы клиентов описаны в начале этого файла. Дополнительно проверьте настройки тестов и веб-интерфейса.

- Тесты используют `VDA_USER=fms-dev` и `VDA_PASSWORD`.
- **веб-UI** — ничего, кроме пароля: при раздаче через шлюз `config.js` из [`ui/config.js`](ui/config.js)
  (`mqttUrl` = `ws://<машина>:8080/mqtt`, `mqttUser` = `fleet-ui`), `mqttPassword` вписать на месте.
