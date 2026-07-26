class SteerByWire
{
public:

    explicit SteerByWire(CANInterface &can)
        : can_(can)
    {}

    void sendSteering(float angle)
    {
    }

    void processFeedback(const can_frame &frame)
    {
    }

private:

    CANInterface &can_;
};
