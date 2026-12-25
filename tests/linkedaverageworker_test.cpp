#include "linkedaverageworker.h"

#include <QCoreApplication>
#include <QEventLoop>
#include <QTimer>

#include <cstring>
#include <iostream>
#include <vector>

namespace
{
QByteArray makeFrame(const std::vector<quint16>& pixels)
{
    QByteArray data;
    data.resize(static_cast<qsizetype>(pixels.size() * sizeof(quint16)));
    std::memcpy(data.data(), pixels.data(), static_cast<size_t>(data.size()));
    return data;
}

std::vector<quint16> readFrame(const QByteArray& data)
{
    std::vector<quint16> pixels(static_cast<size_t>(data.size()) / sizeof(quint16));
    std::memcpy(pixels.data(), data.constData(), static_cast<size_t>(data.size()));
    return pixels;
}

bool runAverageCase(LinkedAverageWorker& worker,
                    quint64 sessionId,
                    const std::vector<std::vector<quint16>>& frames,
                    const std::vector<quint16>& expected)
{
    QByteArray result;
    QEventLoop loop;
    const auto readyConnection = QObject::connect(
        &worker, &LinkedAverageWorker::averageReady, &loop,
        [&](quint64 id, const QString&, int, const QByteArray& image, int, int, int) {
            if (id == sessionId) {
                result = image;
            }
        });
    const auto drainedConnection = QObject::connect(
        &worker, &LinkedAverageWorker::sessionDrained, &loop,
        [&](quint64 id) {
            if (id == sessionId) {
                loop.quit();
            }
        });

    if (!worker.beginSession(sessionId, static_cast<int>(frames.size()))) {
        return false;
    }
    for (size_t i = 0; i < frames.size(); ++i) {
        QString error;
        if (!worker.enqueueFrame(sessionId,
                                 QStringLiteral("test"),
                                 1,
                                 static_cast<int>(i + 1),
                                 static_cast<int>(frames.size()),
                                 makeFrame(frames[i]),
                                 static_cast<int>(expected.size()),
                                 1,
                                 2,
                                 static_cast<int>(i + 1),
                                 static_cast<qint64>(i + 1),
                                 &error)) {
            std::cerr << error.toStdString() << '\n';
            return false;
        }
    }
    worker.endSession(sessionId);

    QTimer::singleShot(3000, &loop, &QEventLoop::quit);
    loop.exec();
    QObject::disconnect(readyConnection);
    QObject::disconnect(drainedConnection);
    return readFrame(result) == expected;
}

bool runContinuousAverageCase(LinkedAverageWorker& worker)
{
    constexpr quint64 sessionId = 4;
    QByteArray result;
    int readyCount = 0;
    int limitCount = 0;
    int acceptedCount = 0;
    QEventLoop loop;
    const auto readyConnection = QObject::connect(
        &worker, &LinkedAverageWorker::averageReady, &loop,
        [&](quint64 id, const QString&, int sequenceNo, const QByteArray& image,
            int, int, int) {
            if (id == sessionId) {
                ++readyCount;
                if (sequenceNo == 1) {
                    result = image;
                }
            }
        });
    const auto acceptedConnection = QObject::connect(
        &worker, &LinkedAverageWorker::continuousFrameAccepted, &loop,
        [&](int accepted, int frameCount) {
            if (frameCount == 3) {
                acceptedCount = accepted;
            }
        });
    const auto limitConnection = QObject::connect(
        &worker, &LinkedAverageWorker::continuousFrameLimitReached, &loop,
        [&](int frameCount) {
            if (frameCount == 3) {
                ++limitCount;
            }
        });
    const auto drainedConnection = QObject::connect(
        &worker, &LinkedAverageWorker::sessionDrained, &loop,
        [&](quint64 id) {
            if (id == sessionId) {
                loop.quit();
            }
        });

    if (!worker.beginContinuousSession(sessionId, QStringLiteral("test"), 3)) {
        return false;
    }
    worker.enqueueContinuousFrame(makeFrame({1, 65535}), 4, 10, 2, 1, 2);
    worker.enqueueContinuousFrame(makeFrame({2, 65535}), 4, 11, 2, 1, 2);
    worker.enqueueContinuousFrame(makeFrame({2, 65535}), 4, 12, 2, 1, 2);

    QTimer::singleShot(3000, &loop, &QEventLoop::quit);
    loop.exec();
    QObject::disconnect(readyConnection);
    QObject::disconnect(acceptedConnection);
    QObject::disconnect(limitConnection);
    QObject::disconnect(drainedConnection);
    return readyCount == 1 && limitCount == 1 && acceptedCount == 3 &&
           readFrame(result) == std::vector<quint16>({1, 65535});
}

bool runIncompleteContinuousCase(LinkedAverageWorker& worker)
{
    constexpr quint64 sessionId = 5;
    int readyCount = 0;
    QEventLoop loop;
    const auto readyConnection = QObject::connect(
        &worker, &LinkedAverageWorker::averageReady, &loop,
        [&](quint64 id, const QString&, int, const QByteArray&, int, int, int) {
            if (id == sessionId) {
                ++readyCount;
            }
        });
    const auto drainedConnection = QObject::connect(
        &worker, &LinkedAverageWorker::sessionDrained, &loop,
        [&](quint64 id) {
            if (id == sessionId) {
                loop.quit();
            }
        });

    if (!worker.beginContinuousSession(sessionId, QStringLiteral("test"), 3)) {
        return false;
    }
    worker.enqueueContinuousFrame(makeFrame({10}), 2, 20, 1, 1, 2);
    worker.enqueueContinuousFrame(makeFrame({20}), 2, 21, 1, 1, 2);
    worker.endContinuousSession(sessionId);

    QTimer::singleShot(3000, &loop, &QEventLoop::quit);
    loop.exec();
    QObject::disconnect(readyConnection);
    QObject::disconnect(drainedConnection);
    return readyCount == 0;
}
}

int main(int argc, char* argv[])
{
    QCoreApplication app(argc, argv);
    LinkedAverageWorker worker;

    if (!runAverageCase(worker, 1, {{0, 1, 65535, 12345}},
                        {0, 1, 65535, 12345})) {
        std::cerr << "single-frame identity failed\n";
        return 1;
    }

    if (!runAverageCase(worker, 2,
                        {{0, 1, 65535}, {1, 2, 65535},
                         {2, 3, 65535}, {3, 4, 65535}},
                        {1, 2, 65535})) {
        std::cerr << "float average and truncation failed\n";
        return 2;
    }

    if (!worker.beginSession(3, 100)) {
        std::cerr << "queue-limit session start failed\n";
        return 3;
    }
    const QByteArray onePixel = makeFrame({42});
    for (int i = 1; i <= 8; ++i) {
        QString error;
        if (!worker.enqueueFrame(3, QStringLiteral("test"), 1, i, 100,
                                 onePixel, 1, 1, 2, i, i, &error)) {
            std::cerr << "queue rejected before capacity\n";
            return 4;
        }
    }
    QString queueError;
    if (worker.enqueueFrame(3, QStringLiteral("test"), 1, 9, 100,
                            onePixel, 1, 1, 2, 9, 9, &queueError) ||
        !queueError.contains(QStringLiteral("队列已满"))) {
        std::cerr << "queue capacity was not enforced\n";
        return 5;
    }
    worker.cancelSession(3);
    QCoreApplication::processEvents();

    if (!runContinuousAverageCase(worker)) {
        std::cerr << "continuous average session failed\n";
        return 6;
    }

    if (!runIncompleteContinuousCase(worker)) {
        std::cerr << "incomplete continuous average was not discarded\n";
        return 7;
    }

    std::cout << "linkedaverageworker tests passed\n";
    return 0;
}
