class BrakeByWire
{
public:

    explicit BrakeByWire(CANInterface &can)
        : can_(can)
    {}

    void sendBrake(bool brake)
    {
        // send brake command
    }

    void processFeedback(const can_frame &frame)
    {
        // decode brake feedback
    }

private:

    CANInterface &can_;
};
