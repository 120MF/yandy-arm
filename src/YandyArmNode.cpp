#include <OF/lib/Node/Node.hpp>
#include <YandyArmData.hpp>

using namespace OF;

// Register Topic for data communication
ONE_TOPIC_REGISTER(YandyArmData, topic_yandy_arm, "yandy_arm_data");

class YandyArmNode : public Node<YandyArmNode> {
public:
    struct Meta {
        static constexpr size_t stack_size = 2048;
        static constexpr int priority = 5;
        static constexpr const char *name = "yandy_arm";
    };

    struct Config {};
    inline static Config config = {};

    bool init() {
        // TODO: Initialize your node here
        return true;
    }

    void run() {
        // TODO: Implement your node's main loop
        int counter = 0;
        while (true) {
            // Example: publish data to topic
            topic_yandy_arm.write({ counter });

            k_msleep(100);
            counter++;
        }
    }

    void cleanup() {
        // TODO: Clean up resources
    }
};

// Register the Node with OneFramework
ONE_NODE_REGISTER(YandyArmNode);
