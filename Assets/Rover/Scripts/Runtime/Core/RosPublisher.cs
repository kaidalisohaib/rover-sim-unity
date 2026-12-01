using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.MessageGeneration;

namespace Rover.Core
{
    /// <summary>Thin publisher wrapper: lazy registration and connection gating (no queue build-up while ROS is down).</summary>
    public class RosPub<T> where T : Message
    {
        public readonly string Topic;
        readonly int _queue;
        readonly bool _latch;
        bool _registered;

        public RosPub(string topic, int queueSize = 10, bool latch = false)
        {
            Topic = topic; _queue = queueSize; _latch = latch;
        }

        public static bool Connected => ROSConnection.IsConnected;

        public void Publish(T msg)
        {
            var ros = ROSConnection.GetOrCreateInstance();
            if (!_registered)
            {
                ros.RegisterPublisher<T>(Topic, _queue, _latch);
                _registered = true;
            }
            if (!Connected) return;
            ros.Publish(Topic, msg);
        }
    }
}
