/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2020, Google Inc.
 *
 * Image Processing Algorithm proxy for qcom-ife
 *
 * This file is auto-generated. Do not edit.
 */

#include <libcamera/ipa/qcom-ife_ipa_proxy.h>

#include <memory>
#include <string>
#include <vector>

#include <libcamera/ipa/ipa_module_info.h>
#include <libcamera/ipa/qcom-ife_ipa_interface.h>
#include <libcamera/ipa/qcom-ife_ipa_serializer.h>

#include <libcamera/base/log.h>
#include <libcamera/base/thread.h>

#include "libcamera/internal/control_serializer.h"
#include "libcamera/internal/ipa_data_serializer.h"
#include "libcamera/internal/ipa_module.h"
#include "libcamera/internal/ipa_proxy.h"
#include "libcamera/internal/ipc_pipe.h"
#include "libcamera/internal/ipc_pipe_unixsocket.h"
#include "libcamera/internal/ipc_unixsocket.h"
#include "libcamera/internal/process.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(IPAProxy)

namespace ipa {

namespace qcom_ife {


IPAProxyQcomIfeThreaded::IPAProxyQcomIfeThreaded(IPAModule *ipam, const CameraManager &cm)
	: IPAProxyQcomIfe(ipam, cm), thread_("IPAProxyQcomIfe")
{
	LOG(IPAProxy, Debug)
		<< "initializing qcom-ife proxy in thread: loading IPA from "
		<< ipam->path();

	if (!ipam->load())
		return;

	IPAInterface *ipai = ipam->createInterface();
	if (!ipai) {
		LOG(IPAProxy, Error)
			<< "Failed to create IPA context for " << ipam->path();
		return;
	}

	ipa_ = std::unique_ptr<IPAQcomIfeInterface>(static_cast<IPAQcomIfeInterface *>(ipai));
	proxy_.setIPA(ipa_.get());


	ipa_->paramsComputed.connect(this, &IPAProxyQcomIfeThreaded::paramsComputedHandler);
	ipa_->statsProcessed.connect(this, &IPAProxyQcomIfeThreaded::statsProcessedHandler);
	ipa_->setSensorControls.connect(this, &IPAProxyQcomIfeThreaded::setSensorControlsHandler);

	valid_ = true;
}

IPAProxyQcomIfeThreaded::~IPAProxyQcomIfeThreaded() = default;


int32_t IPAProxyQcomIfeThreaded::init(
	const IPASettings &settings,
	const IPAConfigInfo &configInfo,
	ControlInfoMap *ipaControls)
{
	int32_t _ret = ipa_->init(settings, configInfo, ipaControls);

	proxy_.moveToThread(&thread_);

	return _ret;
}

void IPAProxyQcomIfeThreaded::start(
	const ControlList &controls,
	StartResult *result)
{
	state_ = ProxyRunning;
	thread_.start();

	return proxy_.invokeMethod(&ThreadProxy::start, ConnectionTypeBlocking, controls, result);
}

void IPAProxyQcomIfeThreaded::stop()
{
	ASSERT(state_ != ProxyStopping);
	if (state_ != ProxyRunning)
		return;

	state_ = ProxyStopping;

	proxy_.invokeMethod(&ThreadProxy::stop, ConnectionTypeBlocking);

	thread_.exit();
	thread_.wait();

	Thread::current()->dispatchMessages(Message::Type::InvokeMessage, this);

	state_ = ProxyStopped;
}

void IPAProxyQcomIfeThreaded::resetParams()
{
	ASSERT(state_ == ProxyRunning);
	proxy_.invokeMethod(&ThreadProxy::resetParams, ConnectionTypeQueued);
}

int32_t IPAProxyQcomIfeThreaded::configure(
	const IPAConfigInfo &configInfo,
	const uint8_t bayerOrder,
	ControlInfoMap *ipaControls)
{
	return ipa_->configure(configInfo, bayerOrder, ipaControls);

}

void IPAProxyQcomIfeThreaded::mapBuffers(
	const std::vector<libcamera::IPABuffer> &buffers,
	const bool readOnly)
{
	return ipa_->mapBuffers(buffers, readOnly);

}

void IPAProxyQcomIfeThreaded::unmapBuffers(
	const std::vector<libcamera::IPABuffer> &buffers)
{
	return ipa_->unmapBuffers(buffers);

}

void IPAProxyQcomIfeThreaded::queueRequest(
	const uint32_t request,
	const ControlList &reqControls)
{
	ASSERT(state_ == ProxyRunning);
	proxy_.invokeMethod(&ThreadProxy::queueRequest, ConnectionTypeQueued, request, reqControls);
}

void IPAProxyQcomIfeThreaded::fillParams(
	const uint32_t request,
	const uint32_t bufferId)
{
	ASSERT(state_ == ProxyRunning);
	proxy_.invokeMethod(&ThreadProxy::fillParams, ConnectionTypeQueued, request, bufferId);
}

void IPAProxyQcomIfeThreaded::processStats(
	const uint32_t request,
	const uint32_t bufferId,
	const ControlList &sensorControls)
{
	ASSERT(state_ == ProxyRunning);
	proxy_.invokeMethod(&ThreadProxy::processStats, ConnectionTypeQueued, request, bufferId, sensorControls);
}



void IPAProxyQcomIfeThreaded::paramsComputedHandler(
	const uint32_t request,
	const uint32_t bytesused)
{
	ASSERT(state_ != ProxyStopped);
	paramsComputed.emit(request, bytesused);
}

void IPAProxyQcomIfeThreaded::statsProcessedHandler(
	const uint32_t request,
	const ControlList &metadata)
{
	ASSERT(state_ != ProxyStopped);
	statsProcessed.emit(request, metadata);
}

void IPAProxyQcomIfeThreaded::setSensorControlsHandler(
	const ControlList &sensorControls)
{
	ASSERT(state_ != ProxyStopped);
	setSensorControls.emit(sensorControls);
}


/* ========================================================================== */

IPAProxyQcomIfeIsolated::IPAProxyQcomIfeIsolated(IPAModule *ipam, const CameraManager &cm)
	: IPAProxyQcomIfe(ipam, cm),
	  controlSerializer_(ControlSerializer::Role::Proxy), seq_(0)
{
	LOG(IPAProxy, Debug)
		<< "initializing qcom-ife proxy in isolation: loading IPA from "
		<< ipam->path();

	const std::string proxyWorkerPath = resolvePath("qcom-ife_ipa_proxy");
	if (proxyWorkerPath.empty()) {
		LOG(IPAProxy, Error) << "Failed to get proxy worker path";
		return;
	}

	auto ipc = std::make_unique<IPCPipeUnixSocket>(ipam->path().c_str(),
						       proxyWorkerPath.c_str());
	if (!ipc->isConnected()) {
		LOG(IPAProxy, Error) << "Failed to create IPCPipe";
		return;
	}

	ipc->recv.connect(this, &IPAProxyQcomIfeIsolated::recvMessage);

	ipc_ = std::move(ipc);
	valid_ = true;
}

IPAProxyQcomIfeIsolated::~IPAProxyQcomIfeIsolated()
{
	if (ipc_) {
		IPCMessage::Header header =
			{ static_cast<uint32_t>(_QcomIfeCmd::Exit), seq_++ };
		IPCMessage msg(header);
		ipc_->sendAsync(msg);
	}
}


int32_t IPAProxyQcomIfeIsolated::init(
	const IPASettings &settings,
	const IPAConfigInfo &configInfo,
	ControlInfoMap *ipaControls)
{
	IPCMessage::Header _header = { static_cast<uint32_t>(_QcomIfeCmd::Init), seq_++ };
	IPCMessage _ipcInputBuf(_header);
	IPCMessage _ipcOutputBuf;


	std::vector<uint8_t> settingsBuf;
	std::tie(settingsBuf, std::ignore) =
		IPADataSerializer<libcamera::IPASettings>::serialize(settings);
	std::vector<uint8_t> configInfoBuf;
	std::tie(configInfoBuf, std::ignore) =
		IPADataSerializer<ipa::qcom_ife::IPAConfigInfo>::serialize(configInfo, &controlSerializer_);
	appendPOD<uint32_t>(_ipcInputBuf.data(), settingsBuf.size());
	appendPOD<uint32_t>(_ipcInputBuf.data(), configInfoBuf.size());
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), settingsBuf.begin(), settingsBuf.end());
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), configInfoBuf.begin(), configInfoBuf.end());


	int _ret = ipc_->sendSync(_ipcInputBuf, &_ipcOutputBuf);
	if (_ret < 0) {
		LOG(IPAProxy, Error) << "Failed to call init: " << _ret;
		return static_cast<int32_t>(_ret);
	}

	int32_t _retValue = IPADataSerializer<int32_t>::deserialize(_ipcOutputBuf.data(), 0);



	const size_t ipaControlsStart = 4;


	if (ipaControls) {
                *ipaControls =
                IPADataSerializer<libcamera::ControlInfoMap>::deserialize(
                	_ipcOutputBuf.data().cbegin() + ipaControlsStart,
                	_ipcOutputBuf.data().cend(),
                	&controlSerializer_);
	}


	return _retValue;

}


void IPAProxyQcomIfeIsolated::start(
	const ControlList &controls,
	StartResult *result)
{
	IPCMessage::Header _header = { static_cast<uint32_t>(_QcomIfeCmd::Start), seq_++ };
	IPCMessage _ipcInputBuf(_header);
	IPCMessage _ipcOutputBuf;


	std::vector<uint8_t> controlsBuf;
	std::tie(controlsBuf, std::ignore) =
		IPADataSerializer<libcamera::ControlList>::serialize(controls, &controlSerializer_);
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), controlsBuf.begin(), controlsBuf.end());


	int _ret = ipc_->sendSync(_ipcInputBuf, &_ipcOutputBuf);
	if (_ret < 0) {
		LOG(IPAProxy, Error) << "Failed to call start: " << _ret;
		return;
	}



	const size_t resultStart = 0;


	if (result) {
                *result =
                IPADataSerializer<ipa::qcom_ife::StartResult>::deserialize(
                	_ipcOutputBuf.data().cbegin() + resultStart,
                	_ipcOutputBuf.data().cend(),
                	&controlSerializer_);
	}

}


void IPAProxyQcomIfeIsolated::stop()
{
	IPCMessage::Header _header = { static_cast<uint32_t>(_QcomIfeCmd::Stop), seq_++ };
	IPCMessage _ipcInputBuf(_header);




	int _ret = ipc_->sendSync(_ipcInputBuf);
	if (_ret < 0) {
		LOG(IPAProxy, Error) << "Failed to call stop: " << _ret;
		return;
	}
}


void IPAProxyQcomIfeIsolated::resetParams()
{
	IPCMessage::Header _header = { static_cast<uint32_t>(_QcomIfeCmd::ResetParams), seq_++ };
	IPCMessage _ipcInputBuf(_header);




	int _ret = ipc_->sendAsync(_ipcInputBuf);
	if (_ret < 0) {
		LOG(IPAProxy, Error) << "Failed to call resetParams: " << _ret;
		return;
	}
}


int32_t IPAProxyQcomIfeIsolated::configure(
	const IPAConfigInfo &configInfo,
	const uint8_t bayerOrder,
	ControlInfoMap *ipaControls)
{
	controlSerializer_.reset();
	IPCMessage::Header _header = { static_cast<uint32_t>(_QcomIfeCmd::Configure), seq_++ };
	IPCMessage _ipcInputBuf(_header);
	IPCMessage _ipcOutputBuf;


	std::vector<uint8_t> configInfoBuf;
	std::tie(configInfoBuf, std::ignore) =
		IPADataSerializer<ipa::qcom_ife::IPAConfigInfo>::serialize(configInfo, &controlSerializer_);
	std::vector<uint8_t> bayerOrderBuf;
	std::tie(bayerOrderBuf, std::ignore) =
		IPADataSerializer<uint8_t>::serialize(bayerOrder);
	appendPOD<uint32_t>(_ipcInputBuf.data(), configInfoBuf.size());
	appendPOD<uint32_t>(_ipcInputBuf.data(), bayerOrderBuf.size());
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), configInfoBuf.begin(), configInfoBuf.end());
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), bayerOrderBuf.begin(), bayerOrderBuf.end());


	int _ret = ipc_->sendSync(_ipcInputBuf, &_ipcOutputBuf);
	if (_ret < 0) {
		LOG(IPAProxy, Error) << "Failed to call configure: " << _ret;
		return static_cast<int32_t>(_ret);
	}

	int32_t _retValue = IPADataSerializer<int32_t>::deserialize(_ipcOutputBuf.data(), 0);



	const size_t ipaControlsStart = 4;


	if (ipaControls) {
                *ipaControls =
                IPADataSerializer<libcamera::ControlInfoMap>::deserialize(
                	_ipcOutputBuf.data().cbegin() + ipaControlsStart,
                	_ipcOutputBuf.data().cend(),
                	&controlSerializer_);
	}


	return _retValue;

}


void IPAProxyQcomIfeIsolated::mapBuffers(
	const std::vector<libcamera::IPABuffer> &buffers,
	const bool readOnly)
{
	IPCMessage::Header _header = { static_cast<uint32_t>(_QcomIfeCmd::MapBuffers), seq_++ };
	IPCMessage _ipcInputBuf(_header);


	std::vector<uint8_t> buffersBuf;
	std::vector<SharedFD> buffersFds;
	std::tie(buffersBuf, buffersFds) =
		IPADataSerializer<std::vector<libcamera::IPABuffer>>::serialize(buffers);
	std::vector<uint8_t> readOnlyBuf;
	std::tie(readOnlyBuf, std::ignore) =
		IPADataSerializer<bool>::serialize(readOnly);
	appendPOD<uint32_t>(_ipcInputBuf.data(), buffersBuf.size());
	appendPOD<uint32_t>(_ipcInputBuf.data(), buffersFds.size());
	appendPOD<uint32_t>(_ipcInputBuf.data(), readOnlyBuf.size());
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), buffersBuf.begin(), buffersBuf.end());
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), readOnlyBuf.begin(), readOnlyBuf.end());
	_ipcInputBuf.fds().insert(_ipcInputBuf.fds().end(), buffersFds.begin(), buffersFds.end());


	int _ret = ipc_->sendSync(_ipcInputBuf);
	if (_ret < 0) {
		LOG(IPAProxy, Error) << "Failed to call mapBuffers: " << _ret;
		return;
	}
}


void IPAProxyQcomIfeIsolated::unmapBuffers(
	const std::vector<libcamera::IPABuffer> &buffers)
{
	IPCMessage::Header _header = { static_cast<uint32_t>(_QcomIfeCmd::UnmapBuffers), seq_++ };
	IPCMessage _ipcInputBuf(_header);


	std::vector<uint8_t> buffersBuf;
	std::vector<SharedFD> buffersFds;
	std::tie(buffersBuf, buffersFds) =
		IPADataSerializer<std::vector<libcamera::IPABuffer>>::serialize(buffers);
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), buffersBuf.begin(), buffersBuf.end());
	_ipcInputBuf.fds().insert(_ipcInputBuf.fds().end(), buffersFds.begin(), buffersFds.end());


	int _ret = ipc_->sendSync(_ipcInputBuf);
	if (_ret < 0) {
		LOG(IPAProxy, Error) << "Failed to call unmapBuffers: " << _ret;
		return;
	}
}


void IPAProxyQcomIfeIsolated::queueRequest(
	const uint32_t request,
	const ControlList &reqControls)
{
	IPCMessage::Header _header = { static_cast<uint32_t>(_QcomIfeCmd::QueueRequest), seq_++ };
	IPCMessage _ipcInputBuf(_header);


	std::vector<uint8_t> requestBuf;
	std::tie(requestBuf, std::ignore) =
		IPADataSerializer<uint32_t>::serialize(request);
	std::vector<uint8_t> reqControlsBuf;
	std::tie(reqControlsBuf, std::ignore) =
		IPADataSerializer<libcamera::ControlList>::serialize(reqControls, &controlSerializer_);
	appendPOD<uint32_t>(_ipcInputBuf.data(), requestBuf.size());
	appendPOD<uint32_t>(_ipcInputBuf.data(), reqControlsBuf.size());
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), requestBuf.begin(), requestBuf.end());
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), reqControlsBuf.begin(), reqControlsBuf.end());


	int _ret = ipc_->sendAsync(_ipcInputBuf);
	if (_ret < 0) {
		LOG(IPAProxy, Error) << "Failed to call queueRequest: " << _ret;
		return;
	}
}


void IPAProxyQcomIfeIsolated::fillParams(
	const uint32_t request,
	const uint32_t bufferId)
{
	IPCMessage::Header _header = { static_cast<uint32_t>(_QcomIfeCmd::FillParams), seq_++ };
	IPCMessage _ipcInputBuf(_header);


	std::vector<uint8_t> requestBuf;
	std::tie(requestBuf, std::ignore) =
		IPADataSerializer<uint32_t>::serialize(request);
	std::vector<uint8_t> bufferIdBuf;
	std::tie(bufferIdBuf, std::ignore) =
		IPADataSerializer<uint32_t>::serialize(bufferId);
	appendPOD<uint32_t>(_ipcInputBuf.data(), requestBuf.size());
	appendPOD<uint32_t>(_ipcInputBuf.data(), bufferIdBuf.size());
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), requestBuf.begin(), requestBuf.end());
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), bufferIdBuf.begin(), bufferIdBuf.end());


	int _ret = ipc_->sendAsync(_ipcInputBuf);
	if (_ret < 0) {
		LOG(IPAProxy, Error) << "Failed to call fillParams: " << _ret;
		return;
	}
}


void IPAProxyQcomIfeIsolated::processStats(
	const uint32_t request,
	const uint32_t bufferId,
	const ControlList &sensorControls)
{
	IPCMessage::Header _header = { static_cast<uint32_t>(_QcomIfeCmd::ProcessStats), seq_++ };
	IPCMessage _ipcInputBuf(_header);


	std::vector<uint8_t> requestBuf;
	std::tie(requestBuf, std::ignore) =
		IPADataSerializer<uint32_t>::serialize(request);
	std::vector<uint8_t> bufferIdBuf;
	std::tie(bufferIdBuf, std::ignore) =
		IPADataSerializer<uint32_t>::serialize(bufferId);
	std::vector<uint8_t> sensorControlsBuf;
	std::tie(sensorControlsBuf, std::ignore) =
		IPADataSerializer<libcamera::ControlList>::serialize(sensorControls, &controlSerializer_);
	appendPOD<uint32_t>(_ipcInputBuf.data(), requestBuf.size());
	appendPOD<uint32_t>(_ipcInputBuf.data(), bufferIdBuf.size());
	appendPOD<uint32_t>(_ipcInputBuf.data(), sensorControlsBuf.size());
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), requestBuf.begin(), requestBuf.end());
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), bufferIdBuf.begin(), bufferIdBuf.end());
	_ipcInputBuf.data().insert(_ipcInputBuf.data().end(), sensorControlsBuf.begin(), sensorControlsBuf.end());


	int _ret = ipc_->sendAsync(_ipcInputBuf);
	if (_ret < 0) {
		LOG(IPAProxy, Error) << "Failed to call processStats: " << _ret;
		return;
	}
}



void IPAProxyQcomIfeIsolated::recvMessage(const IPCMessage &data)
{
	size_t dataSize = data.data().size();
	_QcomIfeEventCmd _cmd = static_cast<_QcomIfeEventCmd>(data.header().cmd);

	switch (_cmd) {
	case _QcomIfeEventCmd::ParamsComputed: {
		paramsComputedHandler(data.data().cbegin(), dataSize, data.fds());
		break;
	}
	case _QcomIfeEventCmd::StatsProcessed: {
		statsProcessedHandler(data.data().cbegin(), dataSize, data.fds());
		break;
	}
	case _QcomIfeEventCmd::SetSensorControls: {
		setSensorControlsHandler(data.data().cbegin(), dataSize, data.fds());
		break;
	}
	default:
		LOG(IPAProxy, Error) << "Unknown command " << static_cast<uint32_t>(_cmd);
	}
}


void IPAProxyQcomIfeIsolated::paramsComputedHandler(
	[[maybe_unused]] std::vector<uint8_t>::const_iterator data,
	[[maybe_unused]] size_t dataSize,
	[[maybe_unused]] const std::vector<SharedFD> &fds)
{

	[[maybe_unused]] const size_t requestBufSize = readPOD<uint32_t>(data, 0, data + dataSize);
	[[maybe_unused]] const size_t bytesusedBufSize = readPOD<uint32_t>(data, 4, data + dataSize);

	const size_t requestStart = 8;
	const size_t bytesusedStart = requestStart + requestBufSize;


	uint32_t request =
        IPADataSerializer<uint32_t>::deserialize(
        	data + requestStart,
        	data + requestStart + requestBufSize);

	uint32_t bytesused =
        IPADataSerializer<uint32_t>::deserialize(
        	data + bytesusedStart,
        	data + bytesusedStart + bytesusedBufSize);

	paramsComputed.emit(request, bytesused);
}

void IPAProxyQcomIfeIsolated::statsProcessedHandler(
	[[maybe_unused]] std::vector<uint8_t>::const_iterator data,
	[[maybe_unused]] size_t dataSize,
	[[maybe_unused]] const std::vector<SharedFD> &fds)
{

	[[maybe_unused]] const size_t requestBufSize = readPOD<uint32_t>(data, 0, data + dataSize);
	[[maybe_unused]] const size_t metadataBufSize = readPOD<uint32_t>(data, 4, data + dataSize);

	const size_t requestStart = 8;
	const size_t metadataStart = requestStart + requestBufSize;


	uint32_t request =
        IPADataSerializer<uint32_t>::deserialize(
        	data + requestStart,
        	data + requestStart + requestBufSize);

	ControlList metadata =
        IPADataSerializer<libcamera::ControlList>::deserialize(
        	data + metadataStart,
        	data + metadataStart + metadataBufSize,
        	&controlSerializer_);

	statsProcessed.emit(request, metadata);
}

void IPAProxyQcomIfeIsolated::setSensorControlsHandler(
	[[maybe_unused]] std::vector<uint8_t>::const_iterator data,
	[[maybe_unused]] size_t dataSize,
	[[maybe_unused]] const std::vector<SharedFD> &fds)
{


	const size_t sensorControlsStart = 0;


	ControlList sensorControls =
        IPADataSerializer<libcamera::ControlList>::deserialize(
        	data + sensorControlsStart,
        	data + dataSize,
        	&controlSerializer_);

	setSensorControls.emit(sensorControls);
}


} /* namespace qcom_ife */

} /* namespace ipa */

} /* namespace libcamera */