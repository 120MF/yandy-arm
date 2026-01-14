#include <OF/lib/Node/Node.hpp>
#include <YandyArmData.hpp>
#include <YandyPacket.hpp>

#include "OF/drivers/output/led_pixel.h"
#include "OF/lib/ControllerHub/ControllerHub.hpp"
#include "OF/lib/NotifyHub/NotifyHub.hpp"

using namespace OF;

LOG_MODULE_REGISTER(YANDY_ARM, CONFIG_YANDY_ARM_LOG_LEVEL);

// Register Topic for data communication
ONE_TOPIC_REGISTER(YandyArmData, topic_yandy_arm, "yandy_arm_data");
#include <one/PID/PidParams.hpp>
#include <one/PID/PidConfig.hpp>
#include <one/PID/PidChain.hpp>

#include <OneMotor/Motor/DJI/DjiMotor.hpp>

#include <OF/lib/CommBridge/CommBridge.hpp>
#include <OF/lib/algo/JointSetpointGenerator.hpp>

#include <OneMotor/Motor/DM/DmMotor.hpp>

// TODO:
//  1. 大部分库都是头文件包含使用，容易忘记在Kconfig里启用对应选项。后续可能需要针对此进行message提示。
//  2. 需要给one-starter提高一点MAIN_STACK_SIZE。
//  3. 自己用state来管理Notify不优雅。

using one::pid::PidParams;
using one::pid::PidConfig;
using one::pid::PidController;
using one::pid::PidChain;
using OneMotor::Motor::DJI::GM6020_Voltage;
using OneMotor::Motor::DJI::M3508;
using OneMotor::Motor::DM::J4310_MIT;
using OneMotor::Motor::DM::J4340_MIT;
using OneMotor::Motor::DM::J8009_MIT;
using OneMotor::Motor::DM::J10010L_MIT;
using OneMotor::Can::CanDriver;
using OneMotor::Motor::DJI::PIDFeatures;
using std::make_unique;

using namespace OF::Units::literals;

static Units::Angle approach(const Units::Angle current, const Units::Angle target, const Units::Angle max_step)
{
    // 计算完全到达目标需要的距离
    const Units::Angle delta = target - current;

    // 将距离限制在 [-max_step, +max_step] 之间
    // 如果距离太远，就只走 max_step；如果距离很近，就直接走完
    const Units::Angle clamped_delta = std::clamp(delta, -max_step, max_step);

    // 返回新位置
    return current + clamped_delta;
}

static constexpr Units::Angle JointZeroPoint[6] = {
    -1.3 * rad,
    0 * rad,
    0 * rad,
    0 * rad,
    0 * rad,
    0 * rad,
};

static constexpr JointSetpointGenerator::Config g_joint_configs[6] = {
    {-4.0 * rad, 2.0 * rad, 1.0f * rad / s, 10 * ms, 0.02f,}, // J1 底座:
    {-1.95 * rad, 0 * rad, 0.5f * rad / s, 10 * ms, 0.02f}, // J2 大臂
    {0 * rad, 2.54 * rad, 0.8f * rad / s, 10 * ms, 0.02f}, // J3 肘部
    {-3.14 * rad, 3.14 * rad, 2.0 * rad / s, 10 * ms, 0.05f}, // J4 腕部旋转
    {0 * rad, 2.54 * rad, 1.5 * rad / s, 10 * ms, 0.02f}, // J5 腕部弯曲
    {-3.14 * rad, 3.14 * rad, 2.0 * rad / s, 10 * ms, 0.05f} // J6 末端
};

std::array g_joint_solver = {
    JointSetpointGenerator::Solver(g_joint_configs[0]),
    JointSetpointGenerator::Solver(g_joint_configs[1]),
    JointSetpointGenerator::Solver(g_joint_configs[2]),
    JointSetpointGenerator::Solver(g_joint_configs[3]),
    JointSetpointGenerator::Solver(g_joint_configs[4]),
    JointSetpointGenerator::Solver(g_joint_configs[5]),
};

using enum ControllerHub::Channel;
static constexpr PidParams<> g_j6_pos_params{
    .Kp = 5.0,
    .Ki = 0.0,
    .Kd = 0.0,
    .MaxOutput = 5.0,
    .Deadband = 50,
    .IntegralLimit = 0,
};
static constexpr PidParams<> g_j6_ang_params{
    .Kp = 0.6,
    .Ki = 0.1,
    .Kd = 0.0, .MaxOutput = 16000,
    .Deadband = 20,
    .IntegralLimit = 3000,
};

static constexpr PidParams<> g_j4_pos_params{
    .Kp = 3.0,
    .Ki = 0.0,
    .Kd = 0.0,
    .MaxOutput = 5.0,
    .Deadband = 0,
    .IntegralLimit = 0,
};
static constexpr PidParams<> g_j4_ang_params{
    .Kp = 3.0,
    .Ki = 0.5,
    .Kd = 0.0,
    .MaxOutput = 16000,
    .Deadband = 0,
    .IntegralLimit = 3000,
};

static constexpr PidConfig<one::pid::Positional, float, PIDFeatures> g_j6_pid_conf1 = {g_j6_pos_params};
static constexpr PidConfig<one::pid::Positional, float, PIDFeatures> g_j6_pid_conf2 = {g_j6_ang_params};

static constexpr PidConfig<one::pid::Positional, float, PIDFeatures> g_j4_pid_conf1 = {g_j4_pos_params};
static constexpr PidConfig<one::pid::Positional, float, PIDFeatures> g_j4_pid_conf2 = {g_j4_ang_params};

static PidChain g_j6_chain(g_j6_pid_conf1, g_j6_pid_conf2);
static PidChain g_j4_chain(g_j4_pid_conf1, g_j4_pid_conf2);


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

    tl::expected<void, OneMotor::Error> enable_all()
    {
        return m_j1->enable()
                    .and_then([&] { return m_j2->enable(); })
                    .and_then([&] { return m_j3->enable(); })
                    .and_then([&] { return m_j4->enable(); })
                    .and_then([&] { return m_j5->enable(); })
                    .and_then([&] { return m_j6->enable(); });
    }

    tl::expected<void, OneMotor::Error> disable_all()
    {
        return m_j1->disable()
                    .and_then([&] { return m_j2->disable(); })
                    .and_then([&] { return m_j3->disable(); })
                    .and_then([&] { return m_j4->disable(); })
                    .and_then([&] { return m_j5->disable(); })
                    .and_then([&] { return m_j6->disable(); });
    }

    tl::expected<void, OneMotor::Error> setMotorPosRef(const uint8_t id, const Units::Angle& ref)
    {
        switch (id + 1)
        {
        case 1:
            return m_j1->setPosRef(ref);
        case 2:
            return m_j2->setPosRef(ref);
        case 3:
            return m_j3->setPosRef(ref);
        case 4:
            return m_j4->setPosRef(ref);
        case 5:
            return m_j5->setPosRef(ref);
        case 6:
            return m_j6->setPosRef(ref);
        default: return {};
        }
    }

    bool init()
    {
        // auto* uart = DEVICE_DT_GET(DT_NODELABEL(usart6));
        // m_bridge = RxOnlyCommBridge<YandyPacket>::create(uart);
        auto* can_device = DEVICE_DT_GET(DT_NODELABEL(can2));
        m_driver = make_unique<CanDriver>(can_device);
        m_j1 = make_unique<J4340_MIT>(*m_driver, 0x01, 0x11);
        m_j2 = make_unique<J10010L_MIT>(*m_driver, 0x02, 0x12);
        m_j3 = make_unique<J8009_MIT>(*m_driver, 0x03, 0x13);
        m_j4 = make_unique<GM6020_Voltage<4, decltype(g_j4_chain)>>(*m_driver, g_j4_chain);
        m_j5 = make_unique<J4310_MIT>(*m_driver, 0x05, 0x15);
        m_j6 = make_unique<M3508<7, decltype(g_j6_chain)>>(*m_driver, g_j6_chain);
        LOG_INF("Created motor objects.");
        (void)m_j1->setPidParams(15, 0, 0.5);
        (void)m_j2->setPidParams(50.0, 0, 1.0);
        (void)m_j3->setPidParams(55.0, 0, 0.7);
        (void)m_j5->setPidParams(16.0, 0, 0.7);
        (void)m_j4->setAngRef(3 * rad / s);
        (void)m_j6->setAngRef(3 * rad / s);
        return
            enable_all()
           .map([] { return true; })
           .value_or(false);
    }


    void run()
    {
        constexpr led_color c_normal = COLOR_HEX("#73e2a7");
        constexpr led_color c_warning = COLOR_HEX("#e7d7c1");

        // m_bridge->start_receive();
        k_msleep(5000); // wait for dm motor

        auto update_poses = [&]()
        {
            auto res1 = m_j1->getStatus();
            if (res1) m_poses[0] = res1->position;
            auto res2 = m_j2->getStatus();
            if (res2) m_poses[1] = res2->position;
            auto res3 = m_j3->getStatus();
            if (res3) m_poses[2] = res3->position;
            auto res4 = m_j4->getStatus();
            if (res4) m_poses[3] = res4->reduced_angle.in(rad);
            auto res5 = m_j5->getStatus();
            if (res5) m_poses[4] = res5->position;
            auto res6 = m_j6->getStatus();
            if (res6) m_poses[5] = res6->reduced_angle.in(rad);
        };
        update_poses();

        for (int i = 0; i < 6; i++)
        {
            g_joint_solver[i].set_current(m_poses[i]);
        }
        while (true)
        {
            k_msleep(10);

            auto state = getControllerData();
            if (!state || state.value()[SW_L] == 2)
            {
                if (!m_warning_status_toggled)
                {
                    NotifyHub::setLEDStatus("yandy-arm", {c_warning, LEDMode::Blink, 2, 250});
                    m_warning_status_toggled = true;
                    m_normal_status_toggled = false;
                }
                LOG_INF("Disconnected or in chassis mode");
                k_sleep(K_MSEC(500));
                continue;
            }
            if (!m_normal_status_toggled)
            {
                NotifyHub::setLEDStatus("yandy-arm", {c_normal, LEDMode::Blink, 2, 250});
                m_normal_status_toggled = true;
                m_warning_status_toggled = false;
            }
            auto value = state.value();

            auto lx = value.percent(LEFT_X);
            auto ly = value.percent(LEFT_Y);
            auto rx = value.percent(RIGHT_X);
            auto ry = value.percent(RIGHT_Y);

            if (value[SW_R] == 1) //右上，归零
            {
                if (!m_zero_toggled) m_zero_toggled = true;
                for (int i = 0; i < 6; ++i)
                {
                    auto target = approach(m_poses[i], JointZeroPoint[i], 0.005 * rad);
                    (void)setMotorPosRef(i, target).or_else([](const auto& e) { LOG_ERR("%s", e.message.c_str()); });
                    m_poses[i] = target;
                }
                continue;
            }
            if (m_zero_toggled)
            {
                for (int i = 0; i < 6; i++)
                {
                    g_joint_solver[i].set_current(m_poses[i]);
                }
                m_zero_toggled = false;
            }
            if (value[SW_R] == 3) // 右中，正常控j1和j2
            {
                // LOG_INF("j1: %f", m_poses[0].numerical_value_in(rad));
                (void)m_j1->setPosRef(g_joint_solver[0].step(-lx))
                           .and_then([&] { return m_j2->setPosRef(g_joint_solver[1].step(-ly)); })
                           .or_else([](const auto& e) { LOG_ERR("%s", e.message.c_str()); });
            }
            else if (value[SW_R] == 2) // 右下，正常控j3、j4、j5、j6
            {
                auto res = g_joint_solver[2].step(ly);
                // LOG_INF("j4: total: %f, tar: %f", m_poses[3].numerical_value_in(rad));
                (void)m_j3->setPosRef(res)
                           .and_then([&] { return m_j4->setPosRef(g_joint_solver[3].step(-lx)); })
                           .and_then([&] { return m_j5->setPosRef(g_joint_solver[4].step(ry)); })
                           .and_then([&] { return m_j6->setPosRef(g_joint_solver[5].step(rx)); })
                           .or_else([](const auto& e) { LOG_ERR("%s", e.message.c_str()); });
            }

            update_poses();
            // auto data = m_bridge->get<YandyPacket>();
            // LOG_INF("%f, %f, %f, %f", data.channels[0], data.channels[1], data.channels[2], data.channels[3]);
        }
    }

    void cleanup()
    {
        // TODO: Clean up resources
    }

private
:
    std::unique_ptr<CanDriver> m_driver;
    std::unique_ptr<J4340_MIT> m_j1;
    std::unique_ptr<J10010L_MIT> m_j2;
    std::unique_ptr<J8009_MIT> m_j3;
    std::unique_ptr<GM6020_Voltage<4, decltype(g_j4_chain)>> m_j4;
    std::unique_ptr<J4310_MIT> m_j5;
    std::unique_ptr<M3508<7, decltype(g_j6_chain)>> m_j6;

    bool m_normal_status_toggled = false;
    bool m_warning_status_toggled = false;
    bool m_zero_toggled = false;

    Units::Angle m_poses[6]{};

    // std::unique_ptr<RxOnlyCommBridge<YandyPacket>> m_bridge;
};

// Register the Node with OneFramework
ONE_NODE_REGISTER(YandyArmNode);
