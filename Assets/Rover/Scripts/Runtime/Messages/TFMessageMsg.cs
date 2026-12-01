// tf2_msgs/TFMessage, hand-written in the MessageGeneration format (not shipped by ROS-TCP-Connector).
using System;
using System.Linq;
using RosMessageTypes.Geometry;
using Unity.Robotics.ROSTCPConnector.MessageGeneration;

namespace RosMessageTypes.Tf2
{
    [Serializable]
    public class TFMessageMsg : Message
    {
        public const string k_RosMessageName = "tf2_msgs/TFMessage";
        public override string RosMessageName => k_RosMessageName;

        public TransformStampedMsg[] transforms;

        public TFMessageMsg() { transforms = new TransformStampedMsg[0]; }
        public TFMessageMsg(TransformStampedMsg[] transforms) { this.transforms = transforms; }

        public static TFMessageMsg Deserialize(MessageDeserializer deserializer) => new TFMessageMsg(deserializer);

        TFMessageMsg(MessageDeserializer deserializer)
        {
            deserializer.Read(out transforms, TransformStampedMsg.Deserialize, deserializer.ReadLength());
        }

        public override void SerializeTo(MessageSerializer serializer)
        {
            serializer.WriteLength(transforms);
            serializer.Write(transforms);
        }

        public override string ToString() => "TFMessageMsg: \ntransforms: " + string.Join(", ", transforms.ToList());

#if UNITY_EDITOR
        [UnityEditor.InitializeOnLoadMethod]
#else
        [UnityEngine.RuntimeInitializeOnLoadMethod]
#endif
        public static void Register() => MessageRegistry.Register(k_RosMessageName, Deserialize);
    }
}
