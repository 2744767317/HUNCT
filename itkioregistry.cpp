#include "itkioregistry.h"

#include <itkMetaImageIOFactory.h>

// 触发 ITK 自动生成的全部 ImageIO 工厂注册（含 MetaImage）。
#include "ITKFactoryRegistration/itkImageIOFactoryRegisterManager.h"

void HnuctEnsureItkImageIORegistered()
{
    static bool registered = false;
    if (registered)
        return;

    itk::MetaImageIOFactory::RegisterOneFactory();
    registered = true;
}
