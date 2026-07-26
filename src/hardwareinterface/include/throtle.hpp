#ifndef THROTTLE_BY_WIRE_HPP
#define THROTTLE_BY_WIRE_HPP

class ThrottleByWire
{
public:

    explicit ThrottleByWire(CANInterface &can)
        : can_(can)
    {}

    void sendThrottle(float throttle)
    {
        // CAN frame generation here
    }

private:

    CANInterface &can_;
};

#endif
