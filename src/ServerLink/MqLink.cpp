#include "MqLink.h"
#include "thirdparty/RabbitMq/qamqpclient.h"
#include "thirdparty/RabbitMq/qamqpexchange.h"
#include "thirdparty/RabbitMq/qamqpqueue.h"
#include "thirdparty/RabbitMq/qamqpchannel.h"
#include "thirdparty/RabbitMq/qamqpglobal.h"

#include <QDebug>
#include <QAbstractSocket>
#include <QDateTime>

MqLink::MqLink(QObject *parent)
    : QObject(parent)
    , _client(nullptr)
    , _exchange(nullptr)
    , _queue(nullptr)
    , _port(5672)
    , _retryMs(5000)
    , _connectRequested(false)
    , _ready(false)
    , _consuming(false)
    , _dropReportMs(0)
{
    _retryTimer = new QTimer(this);
    _retryTimer->setSingleShot(true);
    connect(_retryTimer, &QTimer::timeout, this, &MqLink::onRetryTimer);
}

MqLink::~MqLink()
{
    stop();
}

void MqLink::configure(const QString &host, quint16 port, const QString &vhost,
                       const QString &user, const QString &password,
                       const QString &exchangeName, const QString &bindingKey,
                       int retryMs)
{
    _host = host;
    _port = port;
    _vhost = vhost;
    _user = user;
    _password = password;
    _exchangeName = exchangeName;
    _bindingKey = bindingKey;
    _retryMs = retryMs;
}

void MqLink::start()
{
    _connectRequested = true;
    createClient();
    qInfo() << "[MqLink] 连接RabbitMQ:" << _host << ":" << _port
            << "vhost=" << _vhost;
    _client->connectToHost();
    // 看门狗：本次连接如果没有走到"就绪"，_retryMs 后由 onRetryTimer 重建客户端再试。
    // 不能只依赖 disconnected 信号——TCP 已通但 AMQP 握手卡住时不会有任何回调，
    // 现场表现就是"能 ping 通、但终端一直不动"。
    _retryTimer->start(_retryMs);
}

void MqLink::createClient()
{
    // ============================================================
    // 【重连必须换新客户端 2026-12-03 现场】
    // QAMQP 的 QAmqpClient 内部按"名字"缓存通道对象：
    //   createExchange("kdiss.dog") / createQueue("") 第二次调用直接返回上一代对象，
    //   并且 methodHandlersByChannel 里还挂着上一代的通道（通道号已随旧连接失效）。
    // 复用同一个 client 重连时，declare/consume 打在失效通道上，broker 回
    // channel.close(reply-code=504 CHANNEL_ERROR)，而旧实现只打印不处理、_ready 仍是
    // true，于是继续往死通道 publish → 又是 504 → 看起来"永远连不上"。
    // 所以每次重连都彻底销毁旧 client（exchange/queue 是它的子对象，一并销毁）。
    // ============================================================
    if (_client)
    {
        _client->disconnect(this);   // 先断信号，避免旧客户端销毁时迟到的 disconnected 触发重连
        _client->deleteLater();
        _client = nullptr;
    }
    _exchange = nullptr;
    _queue = nullptr;
    _consuming = false;
    _ready = false;

    _client = new QAmqpClient(this);
    _client->setHost(_host);
    _client->setPort(_port);
    _client->setVirtualHost(_vhost);
    _client->setUsername(_user);
    _client->setPassword(_password);
    // 关掉库自带的自动重连：它和本类的 _retryTimer 会同时发起连接，
    // 一个 client 上跑两次 open，通道状态必然错乱。重连统一由本类负责。
    _client->setAutoReconnect(false);

    connect(_client, &QAmqpClient::connected, this, &MqLink::onConnected);
    connect(_client, &QAmqpClient::disconnected, this, &MqLink::onDisconnected);
    // error 既是信号又是getter，需static_cast消歧
    connect(_client, static_cast<void (QAmqpClient::*)(QAMQP::Error)>(&QAmqpClient::error),
            this, &MqLink::onClientError);
    connect(_client, static_cast<void (QAmqpClient::*)(QAbstractSocket::SocketError)>(&QAmqpClient::socketError),
            this, &MqLink::onSocketError);
}

void MqLink::stop()
{
    _connectRequested = false;
    _retryTimer->stop();
    if (_client)
    {
        _client->disconnectFromHost();
        _client->deleteLater();
        _client = nullptr;
    }
    _exchange = nullptr;
    _queue = nullptr;
    _consuming = false;
    _pending.clear();
    _pendingMime.clear();
    if (_ready)
    {
        _ready = false;
        emit disconnected();
    }
}

bool MqLink::publish(const QString &routingKey, const QByteArray &payload, const QString &mimeType)
{
    if (!_ready || !_exchange)
    {
        // 未就绪时按路由键留一条最新的，链路就绪后补发（flushPending）。
        // 高频报文（状态 10Hz / RTCM）下一拍就会覆盖，不需要真队列；
        // 低频的"标定面板、任务终态"因此不会在启动握手那 100ms 里丢掉。
        _pending.insert(routingKey, payload);
        _pendingMime.insert(routingKey, mimeType);
        // MQ 未就绪时静默丢包在现场很难查（服务器显示"已下发"、狗没动、日志无痕）。
        // 本层只报一次（5s 限流），把"发没发出去"通过返回值交给调用方。
        const qint64 now = QDateTime::currentMSecsSinceEpoch();
        if (now - _dropReportMs >= 5000)
        {
            _dropReportMs = now;
            qWarning().noquote()
                << QStringLiteral("[Link] MQ 未就绪，暂存下发 %1（%2，%3 字节）：%4")
                       .arg(routingKey)
                       .arg(_ready ? QStringLiteral("通道未建立") : QStringLiteral("连接未就绪"))
                       .arg(payload.size())
                       .arg(_ready ? QStringLiteral("等 exchange/queue 建立完再发")
                                   : QStringLiteral("链路就绪后会自动补发一次，持续如此再查 Host/Port"));
        }
        return false;
    }
    // 必须显式指定 mimeType 以命中 QByteArray 重载：
    // 两参数调用会因 QByteArray→QString 隐式转换命中 QString 重载，
    // 二进制负载被当作文本处理（QDataStream 头部的 0x00 字节导致截断）
    _exchange->publish(payload, routingKey, mimeType);
    return true;
}

void MqLink::flushPending()
{
    if (!_ready || !_exchange || _pending.isEmpty())
        return;
    const QHash<QString, QByteArray> pend = _pending;
    const QHash<QString, QString> mimes = _pendingMime;
    _pending.clear();
    _pendingMime.clear();
    for (auto it = pend.constBegin(); it != pend.constEnd(); ++it)
    {
        QString mt = mimes.value(it.key());
        if (mt.isEmpty())
            mt = QStringLiteral("application/octet-stream");
        _exchange->publish(it.value(), it.key(), mt);
    }
    if (!pend.isEmpty())
        qInfo().noquote() << QStringLiteral("[MqLink] 补发未就绪期间暂存的报文 %1 类（每类只留最新一条）")
                                 .arg(pend.size());
}

void MqLink::subscribe(const QString &bindingKey)
{
    _bindingKey = bindingKey;
}

void MqLink::addBindingKey(const QString &key)
{
    const QString k = key.trimmed();
    if (k.isEmpty() || k == _bindingKey || _extraKeys.contains(k))
        return;
    _extraKeys << k;
}

void MqLink::onConnected()
{
    qInfo() << "[MqLink] 已连接，声明交换机:" << _exchangeName;
    setupChannels();
}

void MqLink::setupChannels()
{
    teardownChannels();
    if (!_client || !_client->isConnected())
        return;

    // 声明 Topic 交换机（持久化，供多终端/服务器共用）
    _exchange = _client->createExchange(_exchangeName);
    connect(_exchange, &QAmqpExchange::declared, this, &MqLink::onExchangeDeclared,
            Qt::UniqueConnection);
    connect(_exchange, static_cast<void (QAmqpChannel::*)(QAMQP::Error)>(&QAmqpChannel::error),
            this, &MqLink::onClientError, Qt::UniqueConnection);
    _exchange->declare(QAmqpExchange::Topic, QAmqpExchange::Durable);
}

void MqLink::onExchangeDeclared()
{
    if (!_client || !_client->isConnected())
        return;
    // 自动删除匿名队列：断连即删，避免重启后收到积压的过期指令
    _queue = _client->createQueue();
    connect(_queue, &QAmqpQueue::declared, this, &MqLink::onQueueDeclared,
            Qt::UniqueConnection);
    connect(_queue, &QAmqpQueue::bound, this, &MqLink::onQueueBound,
            Qt::UniqueConnection);
    connect(_queue, &QAmqpQueue::messageReceived, this, &MqLink::onMessageReceived,
            Qt::UniqueConnection);
    connect(_queue, static_cast<void (QAmqpChannel::*)(QAMQP::Error)>(&QAmqpChannel::error),
            this, &MqLink::onClientError, Qt::UniqueConnection);
    _queue->declare(QAmqpQueue::AutoDelete);
}

void MqLink::onQueueDeclared()
{
    if (!_queue)
        return;
    _queue->bind(_exchangeName, _bindingKey);
    // 额外绑定（差分定位等旁路主题）：与本终端指令同队列，由 onMqMessage 按路由键分流
    for (const QString &k : _extraKeys)
        _queue->bind(_exchangeName, k);
    _consuming = false;
}

void MqLink::onQueueBound()
{
    if (!_queue)
        return;
    // 每多一条绑定都会触发 bound；只在中止后首次调用 consume，
    // 避免重复 consume 造成同一消息被投递两次
    if (_consuming)
        return;
    _consuming = true;
    _queue->consume(QAmqpQueue::coNoAck);
    if (!_ready)
    {
        _ready = true;
        QStringList keys = QStringList() << _bindingKey << _extraKeys;
        qInfo() << "[MqLink] 链路就绪，绑定路由键:" << keys.join(QStringLiteral(" / "));
        emit connected();
        // 先发信号（调用方可能在 connected 里立刻发首帧），再补发握手期间攒下的
        flushPending();
    }
}

void MqLink::onMessageReceived()
{
    if (!_queue)
        return;
    const QAmqpMessage msg = _queue->dequeue();
    emit messageReceived(msg.routingKey(), msg.payload());
}

void MqLink::onDisconnected()
{
    teardownChannels();
    // 断开即彻底销毁这一代客户端：下一轮重试必须是全新的 client，
    // 否则 QAMQP 会按名字把上一代已失效的 exchange/queue 还给你（见 createClient 注释）。
    if (_client)
    {
        _client->disconnect(this);
        _client->deleteLater();
        _client = nullptr;
    }
    if (_ready)
    {
        _ready = false;
        emit disconnected();
    }
    // 断连时丢弃暂存：隔了几分钟的"旧任务终态/旧面板"补发出去只会误导服务端
    _pending.clear();
    _pendingMime.clear();
    if (_connectRequested)
    {
        qWarning() << QStringLiteral("[MqLink] 连接断开，%1ms后重建客户端并重试").arg(_retryMs);
        _retryTimer->start(_retryMs);
    }
}

void MqLink::onRetryTimer()
{
    if (!_connectRequested)
        return;
    // 已就绪则看门狗自然停在这里；否则每轮都重建客户端再试
    if (_client && _client->isConnected() && _ready)
        return;
    createClient();
    qInfo() << "[MqLink] 重试连接（重建客户端）...";
    _client->connectToHost();
    _retryTimer->start(_retryMs);
}

void MqLink::onClientError()
{
    QString what;
    // 通道级错误带上 broker 给的原文（QAMQP 只有通道对象保留 errorString）
    if (QAmqpChannel *ch = qobject_cast<QAmqpChannel *>(sender()))
    {
        const QString text = ch->errorString();
        if (!text.isEmpty())
            what = QStringLiteral("AMQP错误 code=%1（%2）")
                       .arg(int(ch->error()))
                       .arg(text);
    }
    if (what.isEmpty())
        what = QStringLiteral("AMQP错误 code=%1").arg(int(_client ? _client->error() : -1));
    emit errorText(what);
    qWarning() << "[MqLink]" << what;

    // ============================================================
    // 【通道级错误必须报废整条链路 2026-12-03 现场】
    // 504 CHANNEL_ERROR 是"这一代 exchange/queue 通道已不可用"，不是网络问题——
    // 所以能 ping 通也连不上属正常：TCP 是通的，坏的是 AMQP 会话里的通道状态。
    // 旧实现只打印不处理，_ready 还留在 true，回采继续往死通道 publish，
    // broker 继续回 504，永远自愈不了。
    // 这里改成：任何通道错误 → 立即 _ready=false、销毁客户端、重建重连。
    // ============================================================
    if (_ready || (_client && _client->isConnected()))
    {
        const bool wasReady = _ready;
        _ready = false;
        teardownChannels();
        if (_client)
        {
            _client->disconnect(this);
            _client->deleteLater();
            _client = nullptr;
        }
        if (wasReady)
            emit disconnected();
        if (_connectRequested)
        {
            qWarning() << QStringLiteral("[MqLink] 通道不可用，报废当前客户端，%1ms后重建").arg(_retryMs);
            _retryTimer->start(_retryMs);
        }
    }
}

void MqLink::onSocketError(QAbstractSocket::SocketError error)
{
    if (!_client)
        return;

    // 按错误类型给出排查方向，避免只打印一句无上下文的错误
    QString hint;
    switch (error)
    {
    case QAbstractSocket::ConnectionRefusedError:
        hint = QStringLiteral("目标端口未监听或防火墙拦截（RabbitMQ 是否已启动？端口是否正确？）");
        break;
    case QAbstractSocket::HostNotFoundError:
        hint = QStringLiteral("主机名无法解析（检查 Host 是否写错）");
        break;
    case QAbstractSocket::SocketTimeoutError:
    case QAbstractSocket::NetworkError:
        hint = QStringLiteral("网络不可达：检查本机与 RabbitMQ 是否同网段、IP 是否正确、路由/防火墙");
        break;
    default:
        hint = _client->errorString();
        break;
    }

    const QString what = QStringLiteral("Socket错误(%1): %2 -> %3:%4，%5")
                             .arg(int(error))
                             .arg(_client->errorString())
                             .arg(_host)
                             .arg(_port)
                             .arg(hint);
    emit errorText(what);
    qWarning().noquote() << "[MqLink]" << what;
}

void MqLink::teardownChannels()
{
    _exchange = nullptr;
    _queue = nullptr;
    _consuming = false;
}
