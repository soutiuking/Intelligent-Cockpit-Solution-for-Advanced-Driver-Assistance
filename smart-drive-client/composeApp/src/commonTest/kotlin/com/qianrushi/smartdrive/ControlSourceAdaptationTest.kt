package com.qianrushi.smartdrive

import com.qianrushi.smartdrive.model.ControlAction
import com.qianrushi.smartdrive.model.ControlSource
import com.qianrushi.smartdrive.model.DashboardState
import com.qianrushi.smartdrive.model.NetworkMode
import com.qianrushi.smartdrive.model.SteeringRangeMode
import com.qianrushi.smartdrive.model.VehicleState
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull

class ControlSourceAdaptationTest {
    @Test
    fun externalTakeoverRequiresThePotentiometerControllerToBeOnline() {
        val offline = readyState(
            controlSource = ControlSource.ExternalController,
            externalControllerOnline = false,
        )
        assertEquals(
            "外部电位器控制器尚未连接",
            actionDeniedReason(offline, ControlAction.Takeover),
        )

        val online = offline.copy(
            vehicle = offline.vehicle.copy(externalControllerOnline = true),
        )
        assertNull(actionDeniedReason(online, ControlAction.Takeover))
    }

    @Test
    fun fixedDemoCannotStartWhileTheExternalSourceIsSelected() {
        val state = readyState(
            mode = "智能驾驶",
            controlSource = ControlSource.ExternalController,
            externalControllerOnline = true,
        )
        assertEquals(
            "请先选择固定示例程序",
            actionDeniedReason(state, ControlAction.DemoStart),
        )
    }

    @Test
    fun selectedSourceButtonIsDisabledButTheOtherSourceCanBeSelected() {
        val state = readyState(controlSource = ControlSource.FixedDemo)
        assertEquals(
            "当前已选择固定示例程序",
            actionDeniedReason(state, ControlAction.SelectFixedSource),
        )
        assertNull(actionDeniedReason(state, ControlAction.SelectExternalSource))
    }

    @Test
    fun controllerHotspotUsesTheNewAsciiSsid() {
        assertEquals("ESP8266-SMART-DRIVE", NetworkMode.ControllerHotspot.wifiSsid)
    }

    @Test
    fun driverConfirmIsEnabledOnlyForAnExternalTakeoverAwaitingWebConfirmation() {
        val waiting = readyState(
            mode = "等待网页确认",
            controlSource = ControlSource.ExternalController,
            externalControllerOnline = true,
        )
        assertEquals(
            "当前没有待网页确认的接管请求",
            actionDeniedReason(waiting, ControlAction.Confirm),
        )
        assertNull(
            actionDeniedReason(
                waiting.copy(vehicle = waiting.vehicle.copy(takeoverPending = true)),
                ControlAction.Confirm,
            ),
        )
    }

    @Test
    fun wheelAssistButtonsDoNotReplaceExternalTakeoverConfirmation() {
        val takeover = readyState(
            mode = "等待网页确认",
            controlSource = ControlSource.ExternalController,
            externalControllerOnline = true,
        ).let { it.copy(vehicle = it.vehicle.copy(takeoverPending = true)) }
        assertEquals(
            "当前没有方向盘端发起的辅助驾驶申请",
            actionDeniedReason(takeover, ControlAction.AssistAccept),
        )

        val wheelRequest = takeover.copy(
            vehicle = takeover.vehicle.copy(takeoverPending = false, assistPending = true),
        )
        assertNull(actionDeniedReason(wheelRequest, ControlAction.AssistAccept))
        assertNull(actionDeniedReason(wheelRequest, ControlAction.AssistReject))
    }

    @Test
    fun guidanceExplainsActivePedalSafetyAndManualFallbackCause() {
        val active = readyState(
            mode = "智能驾驶",
            controlSource = ControlSource.ExternalController,
            externalControllerOnline = true,
        )
        assertEquals(
            "控制已生效：电位器控制转角，油门提高目标速度，刹车降低目标速度；双踏板会立即停车，持续 3 秒才切回人驾。",
            externalControllerNextStep(active),
        )

        val releasing = active.copy(
            vehicle = active.vehicle.copy(
                mode = "等待人驾接管",
                lastManualCause = "外部控制器超过400ms未发送合法意图",
            ),
        )
        assertEquals(
            "正在安全切回人驾。最近原因：外部控制器超过400ms未发送合法意图",
            externalControllerNextStep(releasing),
        )
    }

    @Test
    fun steeringRangeSwitchRequiresManualStoppedNeutralAndCentered() {
        val ready = readyState(controlSource = ControlSource.FixedDemo)
        assertNull(actionDeniedReason(ready, ControlAction.SteeringRangeDemo))

        val smart = ready.copy(vehicle = ready.vehicle.copy(mode = "智能驾驶"))
        assertEquals(
            "仅人驾空闲状态可以切换转向范围",
            actionDeniedReason(smart, ControlAction.SteeringRangeDemo),
        )

        val offCenter = ready.copy(vehicle = ready.vehicle.copy(wheelActualX10 = 101))
        assertEquals(
            "请先将方向盘回中到 ±10° 内",
            actionDeniedReason(offCenter, ControlAction.SteeringRangeDemo),
        )
    }

    @Test
    fun steeringRangeModeUsesDirectionWheelReportedState() {
        assertEquals(
            SteeringRangeMode.Demo,
            SteeringRangeMode.fromWireValue("demo", 720),
        )
        assertEquals(
            SteeringRangeMode.Normal,
            SteeringRangeMode.fromWireValue(null, 1440),
        )

        val demo = readyState(controlSource = ControlSource.FixedDemo).copy(
            vehicle = readyState(controlSource = ControlSource.FixedDemo).vehicle.copy(
                steeringRangeMode = SteeringRangeMode.Demo,
                steeringRangeDegrees = 720,
            ),
        )
        assertEquals(
            "当前已经是演示 720°",
            actionDeniedReason(demo, ControlAction.SteeringRangeDemo),
        )
        assertNull(actionDeniedReason(demo, ControlAction.SteeringRangeNormal))
    }

    private fun readyState(
        mode: String = "人驾",
        controlSource: ControlSource,
        externalControllerOnline: Boolean = false,
    ): DashboardState = DashboardState(
        controlConnected = true,
        safetyConfirmed = true,
        vehicle = VehicleState(
            mode = mode,
            wheelOnline = true,
            wheelAngleKnown = true,
            controlSource = controlSource,
            externalControllerOnline = externalControllerOnline,
        ),
    )
}
