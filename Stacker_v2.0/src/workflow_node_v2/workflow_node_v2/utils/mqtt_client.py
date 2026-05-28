import os
import time
import threading
from collections import deque
from paho.mqtt import client as mqtt_client


class mqttClient(mqtt_client.Client):
    """
    Robust MQTT client wrapper compatible with both Paho v3 and v5.

    Features:
    - Queued subscribe() before connection
    - Queued publish() before connection
    - Safe retry-based publish
    - Callback registry for topic handlers
    """

    def __init__(self, broker, port=1883, use_async_connect=False):
        # Unique client ID for multiple robots/nodes
        client_id = f"workflow_{os.getpid()}_{int(time.time())}"

        super().__init__(
            client_id=client_id,
            clean_session=True,
            protocol=mqtt_client.MQTTv311
        )

        self.broker = broker
        self._client_host_ip = None

        # Queues that hold operations until MQTT connects
        self._topic_callbacks = {}
        self._queued_subs = deque()
        self._queued_pubs = deque()

        # Wrap on_connect and on_message
        self.on_connect = self._on_connect_wrapper
        self.on_message = self._on_message_wrapper

        # Connect safely
        try:
            if use_async_connect:
                self.connect_async(broker, port)
            else:
                self.connect(broker, port)
        except Exception as e:
            print(f"[MQTT] ERROR: Connection failed → {e}")

    # ------------------------------------------------------------
    # MQTT CONNECT HANDLER (supports v3 and v5 callback signatures)
    # ------------------------------------------------------------
    def _on_connect_wrapper(self, client, userdata, *args):
        """
        Handles both:
        - Paho v3: on_connect(client, userdata, flags, rc)
        - Paho v5: on_connect(client, userdata, flags, rc, properties)
        """
        rc = None
        if len(args) >= 1:
            rc = args[-1]

        connected = False
        try:
            connected = (int(rc) == 0)
        except Exception:
            connected = (rc == 0) or (rc is None)

        if connected:
            print("[MQTT] Connected.")

            # Handle queued subscriptions
            queued_subs, self._queued_subs = self._queued_subs, None
            queued_pubs, self._queued_pubs = self._queued_pubs, None

            while queued_subs:
                topic, cb, qos = queued_subs.pop()
                self.subscribe2topic(topic, cb, qos)

            # Handle queued publishes
            while queued_pubs:
                topic, msg, qos, ignore = queued_pubs.pop()
                self.publish2topic(topic, msg, qos, ignore)
        else:
            print(f"[MQTT] Connection failed, rc={rc}")

    # ------------------------------------------------------------
    # MESSAGE HANDLER
    # ------------------------------------------------------------
    def _on_message_wrapper(self, client, userdata, msg):
        """Dispatch incoming messages to registered callback."""
        try:
            payload = msg.payload.decode()
        except Exception:
            payload = msg.payload

        # Use prefix/head/body logic
        div = payload.find("/")
        if div != -1 and msg.topic in self._topic_callbacks:
            head, body = payload[:div], payload[div + 1:]
            handler = self._topic_callbacks[msg.topic]
            threading.Thread(
                target=handler,
                args=(head, body),
                daemon=True
            ).start()

    # ------------------------------------------------------------
    # SUBSCRIBE WRAPPER
    # ------------------------------------------------------------
    def subscribe2topic(self, topic, callback, qos=0):
        """
        Registers a callback for a topic.
        If not connected yet, queues the subscription.
        """
        if self._queued_subs is None:
            if topic not in self._topic_callbacks:
                self.subscribe(topic, qos)
            self._topic_callbacks[topic] = callback
        else:
            self._queued_subs.append((topic, callback, qos))

    # ------------------------------------------------------------
    # PUBLISH WRAPPER (safe, retry-friendly)
    # ------------------------------------------------------------
    def publish2topic(
        self,
        topic,
        message,
        qos=0,
        ignore_result=False,
        retry_delay=0.3,
        max_retries=5
    ):
        """
        Publishes MQTT message with retry support.
        If not connected yet, queues publish.
        """
        if self._queued_pubs is not None:
            self._queued_pubs.append((topic, message, qos, ignore_result))
            return

        prefix = self._client_host_ip or self.broker
        payload = f"{prefix}/{message}"

        attempt = 0

        while True:
            attempt += 1
            try:
                result = self.publish(topic, payload, qos)

                # MQTTMessageInfo.rc (0 = success)
                rc = getattr(result, "rc", None)

                if ignore_result or rc in (0, None):
                    print(f"[MQTT] Sent: '{payload}' → {topic} (attempt {attempt})")
                    break
                else:
                    print(f"[MQTT] Warning: publish rc={rc}, retrying...")
            except Exception as e:
                print(f"[MQTT] ERROR publishing: {e} (attempt {attempt})")

            if ignore_result:
                break

            if attempt >= max_retries:
                print(f"[MQTT] ERROR: giving up after {attempt} attempts.")
                break

            time.sleep(retry_delay)
