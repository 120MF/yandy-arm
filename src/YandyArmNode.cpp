#include <OF/lib/Node/Node.hpp>
#include <YandyArmData.hpp>
#include <YandyPacket.hpp>

using namespace OF;

LOG_MODULE_REGISTER(YANDY_ARM, CONFIG_YANDY_ARM_LOG_LEVEL);

// Register Topic for data communication
ONE_TOPIC_REGISTER(YandyArmData, topic_yandy_arm, "yandy_arm_data");
#include <one/PID/PidParams.hpp>
#include <one/PID/PidConfig.hpp>
#include <one/PID/PidChain.hpp>

#include <OneMotor/Motor/DJI/DjiMotor.hpp>

#include <OF/lib/CommBridge/CommBridge.hpp>

#include <OneMotor/Motor/DM/DmMotor.hpp>

// TODO:
//  1. 大部分库都是头文件包含使用，容易忘记在Kconfig里启用对应选项。后续可能需要针对此进行message提示。
//  2. 需要给one-starter提高一点MAIN_STACK_SIZE。

using one::pid::PidParams;
using one::pid::PidConfig;
using one::pid::PidController;
using one::pid::PidChain;
using OneMotor::Motor::DJI::GM6020_Voltage;
using OneMotor::Motor::DM::J4310_MIT;
using OneMotor::Motor::DM::J4340_MIT;
using OneMotor::Motor::DM::J8009_MIT;
using OneMotor::Motor::DM::J10010L_MIT;
using OneMotor::Can::CanDriver;
using OneMotor::Motor::DJI::PIDFeatures;
using std::make_unique;
static constexpr PidParams<> POS_DEFAULT_PARAMS{
    .Kp = 8.1,
    .Ki = 0.04,
    .Kd = 0.5,
    .MaxOutput = 20000,
    .Deadband = 50,
    .IntegralLimit = 2000,
};
static constexpr PidParams<> ANG_DEFAULT_PARAMS{
    .Kp = 2.5,
    .Ki = 0.05,
    .Kd = 0.5,
    .MaxOutput = 8000,
    .Deadband = 10,
    .IntegralLimit = 100,
};
static constexpr PidConfig<one::pid::Positional, float, PIDFeatures> g_pid_conf1 = {POS_DEFAULT_PARAMS};
static constexpr PidConfig<one::pid::Positional, float, PIDFeatures> g_pid_conf2 = {ANG_DEFAULT_PARAMS};

static PidChain g_chain(g_pid_conf1, g_pid_conf2);


class YandyArmNode : public Node<YandyArmNode>
{
public:
    struct Meta
    {
        static constexpr size_t stack_size = 4096;
        static constexpr int priority = 3;
        static constexpr const char* name = "yandy_arm";
    };

    struct Config
    {
    };

    inline static Config config = {};

    bool init()
    {
        auto* uart = DEVICE_DT_GET(DT_NODELABEL(usart6));
        if (!device_is_ready(uart))
        {
            LOG_ERR("uart1 not ready");
            return false;
        }

        LOG_INF("Init UART dev: %s", uart->name);
        m_bridge = RxOnlyCommBridge<YandyPacket>::create(uart);
        // auto* can_device = DEVICE_DT_GET(DT_NODELABEL(can2));
        // m_driver = make_unique<CanDriver>(can_device);
        // m_j1 = make_unique<J4340_MIT>(*m_driver, 0x01, 0x11);
        // m_j2 = make_unique<J10010L_MIT>(*m_driver, 0x02, 0x12);
        // m_j3 = make_unique<J8009_MIT>(*m_driver, 0x03, 0x13);
        // m_j4 = make_unique<GM6020_Voltage<1, decltype(g_chain)>>(*m_driver, g_chain);
        // m_j5 = make_unique<J4310_MIT>(*m_driver, 0x04, 0x14);
        // m_j6 = make_unique<GM6020_Voltage<2, decltype(g_chain)>>(*m_driver, g_chain);
        // (void)m_j1->enable();
        // (void)m_j2->enable();
        // (void)m_j3->enable();
        // (void)m_j4->enable();
        // (void)m_j5->enable();
        // (void)m_j6->enable();

        return true;
    }

    void run()
    {
        LOG_INF("Run!");
        if (!m_bridge)
        {
            LOG_ERR("CommBridge not initialized");
            return;
        }

        m_bridge->start_receive();
        while (true)
        {
            auto data = m_bridge->get<YandyPacket>();

            LOG_INF("%f, %f, %f, %f", data.channels[0], data.channels[1], data.channels[2], data.channels[3]);
            k_msleep(50);
        }
    }

    void cleanup()
    {
        // TODO: Clean up resources
    }

private:
    std::unique_ptr<CanDriver> m_driver;
    std::unique_ptr<J4340_MIT> m_j1;
    std::unique_ptr<J10010L_MIT> m_j2;
    std::unique_ptr<J8009_MIT> m_j3;
    std::unique_ptr<GM6020_Voltage<1, decltype(g_chain)>> m_j4;
    std::unique_ptr<J4310_MIT> m_j5;
    std::unique_ptr<GM6020_Voltage<2, decltype(g_chain)>> m_j6;

    std::unique_ptr<RxOnlyCommBridge<YandyPacket>> m_bridge;
};

// Register the Node with OneFramework
ONE_NODE_REGISTER(YandyArmNode);
