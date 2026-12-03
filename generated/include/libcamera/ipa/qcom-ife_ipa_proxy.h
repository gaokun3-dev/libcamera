/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2020, Google Inc.
 *
 * Image Processing Algorithm proxy for qcom-ife
 *
 * This file is auto-generated. Do not edit.
 */

#pragma once

#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/qcom-ife_ipa_interface.h>

#include <libcamera/base/object.h>
#include <libcamera/base/thread.h>

#include "libcamera/internal/control_serializer.h"
#include "libcamera/internal/ipa_proxy.h"
#include "libcamera/internal/ipc_pipe.h"
#include "libcamera/internal/ipc_pipe_unixsocket.h"
#include "libcamera/internal/ipc_unixsocket.h"

namespace libcamera {

namespace ipa {

namespace qcom_ife {


class IPAProxyQcomIfeThreaded;
class IPAProxyQcomIfeIsolated;

class IPAProxyQcomIfe : public IPAProxy, public IPAQcomIfeInterface, public Object
{
public:
	static constexpr const char *name() { return "qcom-ife"; }

	using Threaded = IPAProxyQcomIfeThreaded;
	using Isolated = IPAProxyQcomIfeIsolated;

protected:
	using IPAProxy::IPAProxy;
};

class IPAProxyQcomIfeThreaded : public IPAProxyQcomIfe
{
public:
	IPAProxyQcomIfeThreaded(IPAModule *ipam, const CameraManager &cm);
	~IPAProxyQcomIfeThreaded();


        int32_t init(
        	const IPASettings &settings,
        	const IPAConfigInfo &configInfo,
        	ControlInfoMap *ipaControls) override;

        void start(
        	const ControlList &controls,
        	StartResult *result) override;

        void stop() override;

        void resetParams() override;

        int32_t configure(
        	const IPAConfigInfo &configInfo,
        	const uint8_t bayerOrder,
        	ControlInfoMap *ipaControls) override;

        void mapBuffers(
        	const std::vector<libcamera::IPABuffer> &buffers,
        	const bool readOnly) override;

        void unmapBuffers(
        	const std::vector<libcamera::IPABuffer> &buffers) override;

        void queueRequest(
        	const uint32_t request,
        	const ControlList &reqControls) override;

        void fillParams(
        	const uint32_t request,
        	const uint32_t bufferId) override;

        void processStats(
        	const uint32_t request,
        	const uint32_t bufferId,
        	const ControlList &sensorControls) override;


private:

        void paramsComputedHandler(
        	const uint32_t request,
        	const uint32_t bytesused);

        void statsProcessedHandler(
        	const uint32_t request,
        	const ControlList &metadata);

        void setSensorControlsHandler(
        	const ControlList &sensorControls);


	/* Helper class to invoke async functions in another thread. */
	class ThreadProxy : public Object
	{
	public:
		ThreadProxy()
			: ipa_(nullptr)
		{
		}

		void setIPA(IPAQcomIfeInterface *ipa)
		{
			ipa_ = ipa;
		}

		void stop()
		{
			ipa_->stop();
		}

		void start(
                	const ControlList &controls,
                	StartResult *result)
		{
			ipa_->start(controls, result);
		}
		void resetParams()
		{
			ipa_->resetParams();
		}
		void queueRequest(
                	const uint32_t request,
                	const ControlList &reqControls)
		{
			ipa_->queueRequest(request, reqControls);
		}
		void fillParams(
                	const uint32_t request,
                	const uint32_t bufferId)
		{
			ipa_->fillParams(request, bufferId);
		}
		void processStats(
                	const uint32_t request,
                	const uint32_t bufferId,
                	const ControlList &sensorControls)
		{
			ipa_->processStats(request, bufferId, sensorControls);
		}

	private:
		IPAQcomIfeInterface *ipa_;
	};

	Thread thread_;
	ThreadProxy proxy_;
	std::unique_ptr<IPAQcomIfeInterface> ipa_;
};

class IPAProxyQcomIfeIsolated : public IPAProxyQcomIfe
{
public:
	IPAProxyQcomIfeIsolated(IPAModule *ipam, const CameraManager &cm);
	~IPAProxyQcomIfeIsolated();


        int32_t init(
        	const IPASettings &settings,
        	const IPAConfigInfo &configInfo,
        	ControlInfoMap *ipaControls) override;

        void start(
        	const ControlList &controls,
        	StartResult *result) override;

        void stop() override;

        void resetParams() override;

        int32_t configure(
        	const IPAConfigInfo &configInfo,
        	const uint8_t bayerOrder,
        	ControlInfoMap *ipaControls) override;

        void mapBuffers(
        	const std::vector<libcamera::IPABuffer> &buffers,
        	const bool readOnly) override;

        void unmapBuffers(
        	const std::vector<libcamera::IPABuffer> &buffers) override;

        void queueRequest(
        	const uint32_t request,
        	const ControlList &reqControls) override;

        void fillParams(
        	const uint32_t request,
        	const uint32_t bufferId) override;

        void processStats(
        	const uint32_t request,
        	const uint32_t bufferId,
        	const ControlList &sensorControls) override;


private:
	void recvMessage(const IPCMessage &data);


	void paramsComputedHandler(
		std::vector<uint8_t>::const_iterator data,
		size_t dataSize,
		const std::vector<SharedFD> &fds);

	void statsProcessedHandler(
		std::vector<uint8_t>::const_iterator data,
		size_t dataSize,
		const std::vector<SharedFD> &fds);

	void setSensorControlsHandler(
		std::vector<uint8_t>::const_iterator data,
		size_t dataSize,
		const std::vector<SharedFD> &fds);


	std::unique_ptr<IPCPipeUnixSocket> ipc_;

	ControlSerializer controlSerializer_;


	uint32_t seq_;
};

} /* namespace qcom_ife */

} /* namespace ipa */

} /* namespace libcamera */