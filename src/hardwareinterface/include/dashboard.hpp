class Dashboard
{
public:

    explicit Dashboard(CANInterface &can)
        : can_(can)
    {}

    void processFeedback(const can_frame &frame)
    {
    }

private:

    CANInterface &can_;
};
